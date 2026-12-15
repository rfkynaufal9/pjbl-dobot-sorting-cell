"""Langkah 1: pelajari scene. Cetak seluruh objek, posisi, batas sendi.
Jalankan saat CoppeliaSim terbuka dengan scene Soal 3. Salin hasilnya ke logbook."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require("sim")
types = {sim.object_joint_type: "joint", sim.object_shape_type: "shape",
         sim.object_proximitysensor_type: "proxSensor",
         sim.object_visionsensor_type: "visionSensor",
         sim.object_dummy_type: "dummy"}

print(f"{'path':45s} {'tipe':12s} posisi dunia (m)")
for h in sim.getObjectsInTree(sim.handle_scene, sim.handle_all, 0):
    path = sim.getObjectAlias(h, 1)
    t = types.get(sim.getObjectType(h), "other")
    pos = [round(v, 4) for v in sim.getObjectPosition(h, sim.handle_world)]
    extra = ""
    if t == "joint":
        _, (lo, rng) = sim.getJointInterval(h)
        extra = f" limit=[{lo:.3f},{lo+rng:.3f}] rad"
    print(f"{path:45s} {t:12s} {pos}{extra}")
print("\nCek child script scene untuk nama sinyal suction & konveyor.")
