"""Forwards to app.py, where the program lives. start_dashboard.bat does NOT use this file,
so it is safe to delete; it only keeps "py main.py" (and the editor's Run button) working."""
import os
import runpy

runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), "app.py"), run_name="__main__")
