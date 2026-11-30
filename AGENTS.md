# Build and delivery

After a code change, build each affected application, run its relevant tests, and place its verified release files under `build/usb-dfu/deploy/` before reporting completion. This directory is ignored by Git. Check the files on disk and identify the delivered path in the handoff.

For the laptop dashboard and its offline simulator, run the following from the repository root with Python 3.10+ and Node.js 20+ on PATH.

```powershell
node Tests/test_dashboard.mjs
node Tests/test_usb_commands.mjs
node Tests/test_simulator.mjs
python -B Tests/test_ground_launcher.py
python -B Tools/build_dashboard.py
```

The dashboard build checks the JavaScript modules and Python launcher, stages the app in `build/usb-dfu/deploy/Ground Station/`, and verifies the staged bytes. Check the staged app through its launcher. Add new public dashboard files to `Ground Station/dashboard-assets.txt` so serving, deployment, and startup kit packaging stay in sync.

For board firmware changes, use the repository's role-specific build and package verification workflow. Deliver the complete verified package to the matching `flight/` or `ground/` directory beneath `build/usb-dfu/deploy/`. Preserve files belonging to other components when updating one component.
