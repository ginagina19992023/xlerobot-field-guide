# Starter control dashboard

A minimal web dashboard for an XLeRobot: status lights, whitelisted command buttons in workflow
order, job output and an always-visible E-STOP. Standard library only.

```bash
python starter-dashboard/xle_dashboard.py --host 0.0.0.0
```

Then open `http://<jetson-ip>:8770/` and paste the printed token. Edit `commands.json` to add your
own buttons. The layout it follows, the rules behind it and what to add next are in
[section 3 of the guide](../README.md#3-build-your-own-control-dashboard).

`torque_off.py` (run by E-STOP) has not been tested on every setup: try it once with the arms
supported before relying on it, and keep the 12 V plugs within reach.
