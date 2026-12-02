"""Build the two ROS packages and exercise actual DDS/Zenoh RMW processes when installed."""
import csv
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


def probe_ros(root, build):
    env = os.environ.copy()
    result = {}
    available = all(shutil.which(name) for name in ("colcon", "ros2"))
    if not available:
        # Also support conventional Linux installations that have not been sourced.
        setup = Path("/opt/ros/jazzy/setup.sh")
        if setup.is_file():
            raw = subprocess.check_output(["sh","-c",'. "$1" && env -0',"sh",str(setup)])
            env = dict(x.decode().split("=",1) for x in raw.split(b"\0") if b"=" in x)
            available = all(shutil.which(k,path=env.get("PATH")) for k in ("ros2","colcon"))
    if not available:
        detail = "ros2 and/or colcon unavailable; /opt/ros/jazzy/setup.sh unavailable"
        if shutil.which("docker"):
            try:
                p=subprocess.run(["docker","image","ls","--format","{{.Repository}}:{{.Tag}}"],
                                 capture_output=True,text=True,timeout=8)
                detail += "; Docker: " + (p.stderr.strip() if p.returncode else
                                           "local images " + p.stdout.strip())
            except subprocess.TimeoutExpired:
                detail += "; Docker image inventory timed out"
        return {name: {"status":"unavailable","reason":detail} for name in ("ros_build","dds","zenoh")}
    p=subprocess.run(["colcon","--log-base",str(build/"log"),"build","--base-paths",
                      str(root/"ros2_bridge"),"--build-base",str(build/"colcon"),
                      "--install-base",str(build/"install")],env=env,capture_output=True,text=True)
    result["ros_build"]={"status":"passed" if p.returncode==0 else "failed","exit":p.returncode}
    (build/"colcon.log").write_text(p.stdout+p.stderr)
    if p.returncode:
        return {**result,**{k:{"status":"blocked_by_build"} for k in ("dds","zenoh")}}
    raw=subprocess.check_output(["sh","-c",'. "$1" && env -0',"sh",str(build/"install/setup.sh")],env=env)
    env=dict(x.decode().split("=",1) for x in raw.split(b"\0") if b"=" in x)
    for name, rmws in (("dds",("rmw_fastrtps_cpp","rmw_cyclonedds_cpp")),("zenoh",("rmw_zenoh_cpp",))):
        rmw=next((r for r in rmws if not subprocess.run(["ros2","pkg","prefix",r],
                     env=env,capture_output=True).returncode),None)
        if not rmw:
            result[name]={"status":"unavailable","reason":"RMW package not installed"};continue
        proc=[];logs=[]
        runtime={**env,"RMW_IMPLEMENTATION":rmw,"ROS_DOMAIN_ID":"173","RCUTILS_LOGGING_BUFFERED_STREAM":"0"}
        def launch(label,args):
            path=build/(name+"-"+label+".log");logs.append(path)
            with path.open("w") as f:
                p=subprocess.Popen(args,env=runtime,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            proc.append(p);return p
        try:
            from commission_route import export
            from experiments.final_routes import world
            from experiments.navigation import CLEARANCE
            from test_route_release import swept

            if name=="zenoh":
                launch("router",["ros2","run",rmw,"rmw_zenohd"])
                time.sleep(1)
            route=build/(name+".map")
            journal=build/(name+".incarnation")
            export(route,"crossing",4)
            binaries=build/"install/safeage_bridge/lib/safeage_bridge"
            traces=[build/(name+f"-r{i}.csv") for i in range(4)]
            actors=[launch("r"+str(i),[str(binaries/"actuator"),"--ros-args",
                     "-p",f"robot_id:={i}","-p",f"route_map:={route}","-p",f"trace_file:={traces[i]}",
                     "-p","offset_ns:="+str((30000000000,-30000000000,0,0)[i])]) for i in range(4)]
            workers=min(8,os.cpu_count() or 1)
            for _ in range(workers):
                proc.append(subprocess.Popen(["python3","-c","while True: pass"],env=runtime,start_new_session=True))
            args=[str(binaries/"gateway"),"--ros-args","-p",f"route_map:={route}",
                  "-p",f"incarnation_file:={journal}","-p","fixture_drop_report_every:=19",
                  "-p","fixture_drop_command_every:=11","-p","fixture_reorder_every:=7"]
            gw=launch("gateway-first",args)
            time.sleep(5)
            first_kill=time.monotonic_ns()
            gw.kill()
            gw.wait(timeout=3)
            later=launch("gateway-restarted",args)
            time.sleep(6)
            final_kill=time.monotonic_ns()
            later.kill()
            later.wait(timeout=3)
            time.sleep(1.6)
            end=time.monotonic_ns()
            for actor in actors:
                actor.terminate()
                actor.wait(timeout=3)

            def read(path):
                with path.open() as f:
                    return list(csv.DictReader(f))

            rest=[Path(str(t)+".rest") for t in traces]
            if not all(p.is_file() and p.stat().st_size for p in (*rest,*traces)):
                result[name]={"status":"failed","rmw":rmw,"reason":"missing route actuator shutdown traces"}
                continue
            commits=[read(t) for t in traces]
            program_rows=[read(Path(str(t)+".programs")) for t in traces]
            epoch=min((int(r["at_ns"]) for group in program_rows for r in group), default=0)
            programs=[[
                ((int(r["at_ns"])-epoch)*1e-9,(int(r["cut_ns"])-int(r["at_ns"]))*1e-9,
                 *(float(r[k]) for k in ("q_m","v_m_s","target_m_s","a_m_s2")),int(r["segment"]))
                for r in group] for group in program_rows]
            clearance,pair=swept(programs,world("crossing",4,"native"),0.,(end-epoch)*1e-9)
            moving=[any(float(r["target_m_s"])>0 for r in group) for group in program_rows]
            post_restart=[any(float(r["target_m_s"])>0 and int(r["at_ns"])>first_kill for r in group)
                          for group in program_rows]
            resting=[tuple(map(float,p.read_text().split(",")[:2])) for p in rest]
            stable=all(q>0 and v==0 for q,v in resting)
            installs=[int(r["first_positive_ns"])-int(r["received_ns"]) for group in commits for r in group
                      if int(r["first_positive_ns"])]
            brakes=[int(r["brake_ns"])-int(r["expiry_ns"]) for group in commits for r in group if int(r["brake_ns"])]
            offsets=(30000000000,-30000000000,0,0)
            expiring=[int(r["rest_ns"])-offset for group,offset in zip(commits,offsets)
                      for r in group if int(r["brake_ns"])]
            ok=all(moving) and all(post_restart) and stable and clearance>=CLEARANCE
            deadline_ok=bool(installs and brakes) and max(installs)<=1_000_000 and max(brakes)<=0
            result[name]={"status":"passed" if ok else "failed","rmw":rmw,"workers":workers,
                          "mode":1,"gateway_sigkills":2,"final_gateway_kill_ns":final_kill,
                          "reference_clearance_m":clearance,"reference_pair_clearance_m":pair,
                          "reference_moving_actors":sum(moving),"reference_actors_driving_after_restart":sum(post_restart),
                          "reference_rest_after_final_loss":stable,"installs":len(installs),"brake_observations":len(brakes),
                          "last_reference_rest_ns":max(expiring,default=None),
                          "install_misses":sum(v>1_000_000 for v in installs),
                          "model_expiry_misses":sum(v>0 for v in brakes),
                          "model_timing_pass":deadline_ok,"physical_release_qualified":False}
        finally:
            for p in reversed(proc):
                if p.poll() is None:
                    os.killpg(p.pid,signal.SIGTERM)
                    try:p.wait(timeout=2)
                    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
    return result
