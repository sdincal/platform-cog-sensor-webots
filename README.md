# Webots Cloud - CoG + Sensor (Δ) Minimal Template

Use this on https://www.webots.cloud to validate rigid-body CoG and sensor lever arm (Δ).

## Steps (Cloud)
1) Push this folder to a **public GitHub** repo.
2) In **webots.cloud**, create a new simulation pointing to your repo.
3) Set world = `worlds/platform_sensor.wbt`. The controller is `controllers/logger/logger.py`.
4) Edit `config.json` to set CoG (`centerOfMass`) and Δ (`delta_sensor`). Units: meters.
5) Upload your attitude CSV to `input/attitude.csv` (headers: `t,roll_deg,pitch_deg,yaw_deg` or `time,roll,pitch,yaw` in degrees).
6) Run; download `webots_truth.csv` and compare to your script.
