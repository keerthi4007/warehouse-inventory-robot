# Warehouse Inventory Robot

A warehouse robot in NVIDIA Isaac Sim that scans packages on racks and tracks stock with ROS 2 Jazzy.

## How it works

- `tag_scanner.py` reads AprilTags (36h11) from the robot's back camera and publishes each scan, with the tag, its material and its distance, as JSON on `/inventory/scans`.
- `tag_materials.py` is a quick test script: it maps each tag to a material (Aluminium, Steel, Copper, Plastic, Wood, Glass, Rubber) and prints how far away each tag is.
- `inventory_record.py` keeps stock in a SQLite database (`inventory.db`), saves scans from `/inventory/scans`, and publishes the stock on `/inventory/stock`. To take stock, type a tag and an amount in its terminal (for example `1 20`), or publish the same text on `/inventory/take`.
- `tag_dashboard.py` is a web dashboard at http://localhost:8000 that shows which tags the camera sees now and how much stock is left, with a LOW STOCK alert under 20%.

## Built with

- NVIDIA Isaac Sim 6.2
- ROS 2 Jazzy (Fast DDS) on Windows
- Python, OpenCV, SQLite

## Run

1. In each terminal: `cd jazzy_ws`, then `pixi shell`, then set `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (in PowerShell: `$env:RMW_IMPLEMENTATION="rmw_fastrtps_cpp"`).
2. Press Play in Isaac Sim.
3. Run each script in its own terminal, for example `python tag_scanner.py`, `python inventory_record.py` and `python tag_dashboard.py`.
