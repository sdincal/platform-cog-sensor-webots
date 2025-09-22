from controller import Supervisor
import csv, json, math, os
import numpy as np

def Rx(a):
    ca, sa = math.cos(a), math.sin(a)
    return np.array([[1,0,0],[0,ca,-sa],[0,sa,ca]])

def Ry(b):
    cb, sb = math.cos(b), math.sin(b)
    return np.array([[cb,0,sb],[0,1,0],[-sb,0,cb]])

def Rz_pdf(g):
    c, s = math.cos(g), math.sin(g)
    return np.array([[c, s, 0],[-s, c, 0],[0,0,1]])

def mat_to_axis_angle(R):
    theta = math.acos(max(-1.0, min(1.0, (np.trace(R)-1)/2.0)))
    if abs(theta) < 1e-12:
        return (1.0,0.0,0.0,0.0)
    ux = (R[2,1]-R[1,2])/(2*math.sin(theta))
    uy = (R[0,2]-R[2,0])/(2*math.sin(theta))
    uz = (R[1,0]-R[0,1])/(2*math.sin(theta))
    return (ux,uy,uz,theta)

def get_world_pose(node):
    p = node.getPosition()
    Rf = node.getOrientation()
    R = np.array([[Rf[0],Rf[1],Rf[2]],[Rf[3],Rf[4],Rf[5]],[Rf[6],Rf[7],Rf[8]]])
    return np.array(p), R

CONFIG_PATH = os.path.join(os.path.dirname(__file__), "..", "..", "config.json")
with open(CONFIG_PATH, "r") as f:
    cfg = json.load(f)

dt_ms = int(cfg.get("time_step_ms", 10))
csv_path = cfg.get("csv_file", "input/attitude.csv")
cog = np.array(cfg.get("centerOfMass", [0,0,0]), dtype=float)
delta = np.array(cfg.get("delta_sensor", [0,0,0]), dtype=float)

sup = Supervisor()
platform = sup.getFromDef("PLATFORM")
sensor   = sup.getFromDef("SENSOR")
if platform is None or sensor is None:
    raise RuntimeError("PLATFORM or SENSOR not found in world.")

# Set CoG and Δ
phys = platform.getField("physics")
if phys is not None:
    phys.getSFNode().getField("centerOfMass").setSFVec3f(list(cog))
sensor.getField("translation").setSFVec3f(list(delta))

plat_rot_field = platform.getField("rotation")

def load_attitude(csv_file):
    rows = []
    with open(csv_file, newline="") as f:
        r = csv.DictReader(f)
        for row in r:
            t  = float(row.get("t", row.get("time", 0.0)))
            rd = float(row.get("roll_deg", row.get("roll", 0.0)))
            pd = float(row.get("pitch_deg", row.get("pitch", 0.0)))
            yd = float(row.get("yaw_deg", row.get("yaw", 0.0)))
            rows.append((t, math.radians(rd), math.radians(pd), math.radians(yd)))
    return rows

att = load_attitude(os.path.join(os.path.dirname(__file__), "..", "..", csv_path))

out_path = os.path.join(os.path.dirname(__file__), "..", "..", "webots_truth.csv")
with open(out_path, "w", newline="") as f:
    wr = csv.writer(f)
    wr.writerow(["t","p_cog_x","p_cog_y","p_cog_z","p_sns_x","p_sns_y","p_sns_z",
                 "r11","r12","r13","r21","r22","r23","r31","r32","r33"])
    for (t, roll, pitch, yaw) in att:
        R = Rz_pdf(yaw) @ Ry(pitch) @ Rx(roll)
        ux,uy,uz,th = mat_to_axis_angle(R)
        plat_rot_field.setSFRotation([ux,uy,uz,th])
        sup.step(dt_ms)
        p_cog, R_cog = get_world_pose(platform)
        p_sns, R_sns = get_world_pose(sensor)
        wr.writerow([t, *p_cog.tolist(), *p_sns.tolist(),
                     R_sns[0,0],R_sns[0,1],R_sns[0,2],
                     R_sns[1,0],R_sns[1,1],R_sns[1,2],
                     R_sns[2,0],R_sns[2,1],R_sns[2,2]])
