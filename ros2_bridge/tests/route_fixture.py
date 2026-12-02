"""Export the first positive on-route authority through the primary run entry point."""
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from native.protocol import Frame,PROBE
from experiments.final_simulation import run
from experiments.final_routes import world


def build():
    scenario=("crossing","light",9041,"B-Full")
    selected=[]
    class Captured(Exception):pass
    def observe(state,cmd):
        if state.progress_mm==0 and cmd.endpoint_mm>100 and cmd.speed_limit_mm_s>0:
            selected.append((state,cmd));raise Captured
    try:run(*scenario,frame_sink=observe)
    except Captured:pass
    if not selected:raise AssertionError("primary entry point did not issue positive authority")
    s,c=selected[0]
    p=Frame(PROBE,s.robot,s.controller_epoch,s.robot_epoch,s.seq,t0=s.t0,flags=1)
    path=world(scenario[0],scenario[2],"native").paths[s.robot]
    return {"scene":scenario[0],"regime":scenario[1],"seed":scenario[2],"policy":scenario[3],
            "robot":s.robot,"points":path.points,"probe":p.encode().hex(),
            "state":s.encode().hex(),"command":c.encode().hex()}


if __name__=="__main__":
    dest=Path(sys.argv[1])
    dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_text(json.dumps(build(),indent=2)+"\n")
