"""The original continuous quartic scorer with all pair minima exposed."""
import ctypes as C
import hashlib
from functools import lru_cache
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from .evaluation import array
from .navigation import DT,RADIUS


@lru_cache(maxsize=1)
def scorer():
    src=Path(__file__).with_suffix(".cpp")
    compiler=os.environ.get("CXX","c++")
    flags=("-O2","-std=c++17","-fPIC","-shared","-ffp-contract=off")
    payload=src.read_bytes()+src.with_name("evaluation.cpp").read_bytes()+repr(flags).encode()
    ident=hashlib.sha256(payload+subprocess.check_output([compiler,"--version"])).hexdigest()
    folder=src.parents[1]/"build"/"evaluation"
    folder.mkdir(parents=True,exist_ok=True)
    path=folder/(ident+(".dylib" if sys.platform=="darwin" else ".so"))
    if not path.exists():
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            out=Path(tmp)/path.name
            subprocess.run([compiler,*flags,str(src),"-o",str(out)],check=True)
            os.replace(out,path)
    fn=C.CDLL(str(path)).route_score
    ptr=C.POINTER(C.c_double)
    fn.argtypes=[ptr,ptr,C.c_int,ptr,ptr,C.c_double,C.c_double,ptr]
    fn.restype=None
    return fn


class Scores:
    def __init__(self,w):
        self.fn=scorer()
        self.obs=array(w.obstacles)
        self.nobs=len(w.obstacles)
        self.bounds=(C.c_double*4)(*w.bounds)
        self.out=(C.c_double*8)()
        self.minimum=[float("inf")]*8

    def step(self,state,u):
        self.fn(array(state),array(u),self.nobs,self.obs,self.bounds,RADIUS,DT,self.out)
        for i in range(8):
            self.minimum[i]=min(self.minimum[i],self.out[i])
        return self.out[0]
