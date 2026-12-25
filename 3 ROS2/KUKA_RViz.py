import os, time, signal, subprocess, tempfile, ctypes as C
from pathlib import Path
from contextlib import contextmanager

def windows():
    x=C.CDLL("libX11.so.6")
    ignore=C.CFUNCTYPE(C.c_int,C.c_void_p,C.c_void_p)(lambda d,e:0)
    x.XSetErrorHandler(ignore)
    x.XOpenDisplay.restype=C.c_void_p
    d=C.c_void_p(x.XOpenDisplay(None))
    if not d: raise RuntimeError("Cannot connect to WSLg X display")
    root,parent,ids,n=C.c_ulong(),C.c_ulong(),C.POINTER(C.c_ulong)(),C.c_uint()
    out={}
    class Attr(C.Structure):
        _fields_=[('geometry',C.c_int*6),('visual',C.c_void_p),('root',C.c_ulong),('flags',C.c_int*4),('planes',C.c_ulong),('pixel',C.c_ulong),('save',C.c_int),('map',C.c_ulong),('installed',C.c_int),('state',C.c_int),('extra',C.c_byte*256)]
    def inspect(parent_id,depth):
        ids,n=C.POINTER(C.c_ulong)(),C.c_uint()
        x.XQueryTree(d,parent_id,*[C.byref(a) for a in (root,parent,ids,n)])
        for j in range(n.value):
            a=Attr()
            if not x.XGetWindowAttributes(d,ids[j],C.byref(a)) or a.state!=2: continue
            name=C.c_char_p()
            if x.XFetchName(d,ids[j],C.byref(name)) and name.value:
                title=name.value.decode(errors='replace')
                if 'rviz' in title.lower(): out[ids[j]]=title
                x.XFree(name)
            if depth: inspect(ids[j],depth-1)
        x.XFree(ids)
    inspect(x.XDefaultRootWindow(d),2)
    x.XCloseDisplay(d)
    return out

@contextmanager
def start(cmd,**kw):
    p=subprocess.Popen(cmd,start_new_session=True,**kw)
    try: yield p
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try: p.communicate(timeout=30)
            except subprocess.TimeoutExpired:
                print("Cleanup stalled, stopping this demo group.", flush=True)
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.communicate(timeout=5)
def alarm(*args): raise TimeoutError("Controller did not complete within 5 minutes.")
signal.signal(signal.SIGALRM,alarm)
pkg="kuka_iiwa14_description"
launch=Path(__file__).resolve().parent/pkg/'launch/torque_loop.launch.py'
cfg=Path(__file__).resolve().parent/pkg/'rviz/view.rviz'
def demo(law):
    old=windows()
    with start(['rviz2','-d',str(cfg),'--ros-args','-p','use_sim_time:=true']) as view:
        for _ in range(120):
            time.sleep(.5)
            if view.poll() is not None: raise RuntimeError("RViz exited")
            current=windows()
            new=[v for k,v in current.items() if k not in old and 'rviz' in v.lower()]
            if new:
                print('RViz window mapped:',new)
                break
        else: raise RuntimeError("No mapped RViz view within 60 seconds")
        with start(['ros2','launch',str(launch),'weld_tip:=true','initial_position:=[0.0,0.0,0.0,0.0,0.0,0.0,0.0]','law:='+law,'rviz:=false'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True) as proc:
            signal.alarm(300)
            try:
                for line in proc.stdout:
                    print(line,end='')
                    if view.poll() is not None or 'process has died' in line: raise RuntimeError("Demo interrupted")
                    if 'lap 1 ['+law+']' in line and 'tracking:' in line:
                        return line.split('tracking:')[-1].strip()
                raise RuntimeError("Controller exited early")
            finally: signal.alarm(0)
with tempfile.TemporaryDirectory(prefix='iiwa-') as runtime:
    os.environ.update(XDG_RUNTIME_DIR=runtime,QT_QPA_PLATFORM='xcb',LIBGL_ALWAYS_SOFTWARE='1',GALLIUM_DRIVER='llvmpipe',OPENBLAS_NUM_THREADS='1',LP_NUM_THREADS='2',PYTHONDONTWRITEBYTECODE='1',ROS_DOMAIN_ID='47',ROS_LOCALHOST_ONLY='1')
    results={}
    for i,(name,law) in enumerate([('IJC','ijc'),('PDG','pd_g'),('CTC','id_pd')],1):
        print(f'\n===== {i}/3    {name}    {law} =====')
        results[name]=demo(law)
    for name,val in results.items(): print(name,val)

