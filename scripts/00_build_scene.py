"""Membangun scene Soal 3 di CoppeliaSim. Gunakan SCENE BARU (File > New scene), simulasi STOP.

Temuan dari scene: Dobot asli menghadap -Y dan yaw motor1 hanya +-90 deg. Maka model Dobot
DIPUTAR +90 deg (sumbu z) agar q1=0 menghadap +X. Kerangka kinematika = kerangka dunia
(Dobot di origin, +X depan, +Z atas). Semua objek ditaruh di setengah bidang x>=0.

Layout (meter):
  - Konveyor sejajar sumbu X di y=-0.19 (di samping lengan), permukaan z=0.04, sabuk bergerak ke -X.
  - Spawn balok di x=+0.50, color sensor di x=0.30, stasiun ambil (proximity) di x=0.15.
  - 3 wadah di sisi y>0 pada radius 0.22 dari lengan, sudut +20/+50/+80 deg.
Sinyal: beltVelocity (float, m/s), spawnInterval (float, s; 0=mati), spawnedCount, missedCount (int)
"""
import os, json, math, time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require("sim")
if sim.getSimulationState() != sim.simulation_stopped:
    sim.stopSimulation(); time.sleep(1.0)

def exists(path):
    try: sim.getObject(path); return True
    except Exception: return False

if exists("/Conveyor"):
    raise SystemExit("Scene sudah berisi /Conveyor. Buat scene baru (File > New scene) lalu jalankan lagi.")

def set_pos(h, p):                      # urutan argumen berbeda antar versi CoppeliaSim
    try: sim.setObjectPosition(h, p, sim.handle_world)
    except Exception: sim.setObjectPosition(h, sim.handle_world, p)

def set_ori(h, o):
    try: sim.setObjectOrientation(h, o, sim.handle_world)
    except Exception: sim.setObjectOrientation(h, sim.handle_world, o)

def shape(kind, name, size, pos, color):
    h = sim.createPrimitiveShape(kind, size, 0)
    sim.setObjectAlias(h, name)
    set_pos(h, pos)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
    return h

layout = {}

# ---------- Dobot Magician ----------
if exists("/Dobot"):
    dobot = sim.getObject("/Dobot")
else:
    dobot = None
    for rel in ["robots/non-mobile/Dobot.ttm", "robots/non-mobile/Dobot Magician.ttm",
                "robots/non-mobile/DobotMagician.ttm"]:
        try:
            base = sim.getStringParam(sim.stringparam_application_path)
            dobot = sim.loadModel(os.path.join(base, "models", rel)); break
        except Exception:
            continue
if dobot is None:
    raise SystemExit("Model Dobot tidak ditemukan. Seret dari Model Browser (robots > non-mobile), jalankan lagi.")
set_pos(dobot, [0.0, 0.0, 0.0])
set_ori(dobot, [0.0, 0.0, math.pi / 2])          # q1=0 menghadap +X
layout["dobot"] = {"pos": [0, 0, 0], "yaw_deg": 90, "forward": "+X (q1=0)"}

# Objek 'Cuboid' bawaan model (di dekat jangkauan lengan) disembunyikan & dinonaktifkan tabrakannya
if exists("/Dobot/Cuboid"):
    c = sim.getObject("/Dobot/Cuboid")
    try:
        bb = [sim.getObjectFloatParam(c, k) for k in (
            sim.objfloatparam_objbbox_min_x, sim.objfloatparam_objbbox_min_y, sim.objfloatparam_objbbox_min_z,
            sim.objfloatparam_objbbox_max_x, sim.objfloatparam_objbbox_max_y, sim.objfloatparam_objbbox_max_z)]
        print("Dobot/Cuboid bbox lokal:", [round(v, 4) for v in bb])
    except Exception: pass
    sim.setObjectInt32Param(c, sim.shapeintparam_respondable, 0)
    sim.setObjectInt32Param(c, sim.objintparam_visibility_layer, 0)
    try: sim.setObjectSpecialProperty(c, 0)
    except Exception: pass

# ---------- Konveyor (sejajar X) ----------
BELT_Y, BELT_XC, BELT_L, BELT_W, BELT_H = -0.19, 0.15, 0.70, 0.08, 0.04
X_SPAWN, X_END = BELT_XC + BELT_L / 2 - 0.0, BELT_XC - BELT_L / 2     # 0.50 dan -0.20
conv = shape(sim.primitiveshape_cuboid, "Conveyor", [BELT_L, BELT_W, BELT_H],
             [BELT_XC, BELT_Y, BELT_H / 2], [0.25, 0.25, 0.25])
layout["conveyor"] = {"y": BELT_Y, "x_range": [X_END, X_SPAWN], "top_z": BELT_H,
                      "flow": "-X", "pick_x": 0.15, "color_sensor_x": 0.30}

# ---------- 3 wadah (polar dari lengan) ----------
for name, phi, col in [("red", 20, [1, 0.2, 0.2]), ("green", 50, [0.2, 1, 0.2]), ("blue", 80, [0.2, 0.2, 1])]:
    x, y = 0.22 * math.cos(math.radians(phi)), 0.22 * math.sin(math.radians(phi))
    shape(sim.primitiveshape_cylinder, f"Bin_{name}", [0.10, 0.10, 0.02], [x, y, 0.01], col)
    layout[f"bin_{name}"] = [round(x, 4), round(y, 4)]

# ---------- Sensor ----------
vs = sim.createVisionSensor(2, [64, 64, 0, 0], [0.01, 0.5, 0.6, 0.01, 0.01, 0.01, 0, 0, 0, 0, 0])
sim.setObjectAlias(vs, "ColorSensor")
set_pos(vs, [0.30, BELT_Y, 0.20]); set_ori(vs, [math.pi, 0, 0])          # menghadap ke bawah

# Proximity: sinar HORIZONTAL melintang sabuk (agar tidak mendeteksi lengan Dobot dari atas)
ps = sim.createProximitySensor(sim.proximitysensor_ray_subtype, 16, 0, [2, 2, 1, 1, 1, 1, 0, 0],
                               [0.0, 0.12, 0.01, 0.01, 0.01, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0])
sim.setObjectAlias(ps, "ProxSensor")
set_pos(ps, [0.15, BELT_Y - 0.06, 0.055]); set_ori(ps, [-math.pi / 2, 0, 0])  # menembak ke +Y

# ---------- Script konveyor + spawner (Lua pada Conveyor) ----------
LUA = r'''
function setP(h,p)
  if not pcall(sim.setObjectPosition,h,p,sim.handle_world) then
    sim.setObjectPosition(h,sim.handle_world,p)
  end
end
function spawn()
  n=n+1
  local cname=names[math.random(1,3)]
  local h=sim.createPrimitiveShape(sim.primitiveshape_cuboid,{0.03,0.03,0.03},0)
  sim.setObjectAlias(h,'cube_'..cname..'_'..n)
  sim.setShapeColor(h,nil,sim.colorcomponent_ambient_diffuse,colors[cname])
  sim.setObjectInt32Param(h,sim.shapeintparam_static,0)
  sim.setObjectInt32Param(h,sim.shapeintparam_respondable,1)
  sim.setShapeMass(h,0.02)
  setP(h,{__XS__,__BY__,0.058})
  cubes[#cubes+1]=h
  sim.setInt32Signal('spawnedCount',n)
end
function sysCall_init()
  sim=require('sim')
  cubes={}; n=0; missed=0; nextSpawn=1.0
  colors={red={1,0,0},green={0,1,0},blue={0,0,1}}
  names={'red','green','blue'}
  math.randomseed(42)
  sim.setFloatSignal('beltVelocity',0)
  sim.setFloatSignal('spawnInterval',0)
  sim.setInt32Signal('spawnedCount',0)
  sim.setInt32Signal('missedCount',0)
end
function sysCall_actuation()
  local dt=sim.getSimulationTimeStep()
  local t=sim.getSimulationTime()
  local v=sim.getFloatSignal('beltVelocity') or 0
  local itv=sim.getFloatSignal('spawnInterval') or 0
  if itv>0 and t>=nextSpawn then spawn(); nextSpawn=t+itv end
  for i=#cubes,1,-1 do
    local h=cubes[i]
    local ok,p=pcall(sim.getObjectPosition,h,sim.handle_world)
    if not ok then
      table.remove(cubes,i)
    else
      local onBelt=math.abs(p[2]-(__BY__))<0.04 and p[3]<0.07 and p[3]>0.03 and p[1]>__XE__
      if onBelt and v~=0 then p[1]=p[1]-v*dt; setP(h,p) end
      if p[1]<=__XE__ and p[3]>0.03 and math.abs(p[2]-(__BY__))<0.05 then
        missed=missed+1; sim.setInt32Signal('missedCount',missed)
        sim.removeObject(h); table.remove(cubes,i)      -- balok terlewat
      end
    end
  end
end
'''.replace("__XS__", str(X_SPAWN)).replace("__XE__", str(X_END)).replace("__BY__", str(BELT_Y))
script = sim.addScript(sim.scripttype_simulation)
sim.setScriptStringParam(script, sim.scriptstringparam_text, LUA)
sim.associateScriptWithObject(script, conv)

# ---------- simpan ----------
here = os.path.dirname(os.path.abspath(__file__))
os.makedirs(os.path.join(here, "..", "data"), exist_ok=True)
scene_path = os.path.abspath(os.path.join(here, "..", "data", "sorting_scene.ttt"))
try: sim.saveScene(scene_path); print("Scene tersimpan:", scene_path)
except Exception as e: print("Simpan manual lewat File > Save scene as... (", e, ")")
json.dump(layout, open(os.path.join(here, "..", "data", "scene_layout.json"), "w"), indent=2)
print("Layout:", json.dumps(layout, indent=1))
print("Berikutnya: python scripts/03_inspect_dobot.py")
