"""SeedDropperV2_AutoRun: Fusion add-in that builds Seed Dropper V2 with no Shift+S.

WHAT IT DOES
    Fusion loads this add-in by itself at start-up (runOnStartup in the
    .manifest). Whenever a design becomes active, it checks:
        - is the design's name starting with "Seed Dropper"?
        - are the V2 parts (GB_base ...) NOT in it yet?
    If both are true it runs the same build as the SeedDropperV2 script:
    STEP backup of the current design to export/SeedDropper_BEFORE_V2_<date>.step,
    old components hidden and renamed OLD_..., V2 parts built, STLs + STEP
    exported, and the design saved as a new version. If V2 is already in the
    design it does nothing, so it never builds twice.

WHERE FILES GO
    export_dir in config.json if set, otherwise export/ next to this file.
    All paths are relative to this file's folder; nothing is hardcoded.

INSTALL
    Copy this whole SeedDropperV2_AutoRun folder into Fusion's add-ins folder:
        %APPDATA%\\Autodesk\\Autodesk Fusion 360\\API\\AddIns\\
    then (re)start Fusion and open the Seed Dropper design.

TO REBUILD LATER
    Delete the GB_... and RED_... components (or open a fresh copy named
    "Seed Dropper ..."), or run the SeedDropperV2 script with Shift+S.

TO TURN IT OFF
    Shift+S > Add-Ins tab > SeedDropperV2_AutoRun > untick "Run on Startup",
    or delete this folder.
"""

import importlib.util
import json
import os
import traceback

import adsk.core
import adsk.fusion

HERE = os.path.dirname(os.path.realpath(os.path.abspath(__file__)))
EVENT_ID = "SeedDropperV2_AutoRun_check"

_app = None
_ui = None
_custom_event = None
_handlers = []      # keep handler objects alive (Fusion only holds weak refs)
_busy = False
_builder = None


def _load_builder():
    """Load seeddropper_v2_build.py from this folder and point its exports."""
    global _builder
    if _builder is None:
        path = os.path.join(HERE, "seeddropper_v2_build.py")
        spec = importlib.util.spec_from_file_location("seeddropper_v2_build", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        export_dir = ""
        cfg = os.path.join(HERE, "config.json")
        if os.path.isfile(cfg):
            with open(cfg, "r", encoding="utf-8") as f:
                export_dir = (json.load(f).get("export_dir") or "").strip()
        if export_dir:
            # relative entries are taken relative to this add-in folder
            mod.EXPORT_DIR = os.path.normpath(os.path.join(HERE, os.path.expandvars(export_dir)))
        else:
            mod.EXPORT_DIR = os.path.join(HERE, "export")
        _builder = mod
    return _builder


def _check_and_build():
    """Build V2 in the active design if it's a Seed Dropper design without V2."""
    global _busy
    if _busy:
        return
    _busy = True
    try:
        b = _load_builder()
        if not b.is_target_design(_app):
            return
        design = adsk.fusion.Design.cast(_app.activeProduct)
        if b.already_built(design):
            return
        doc = _app.activeDocument
        msg = b.build(_app)
        try:
            doc.save("Seed Dropper V2 built by SeedDropperV2_AutoRun")
            msg += "\n\nSaved as a new version (the old one is in the version history)."
        except Exception:
            msg += "\n\nCould not save automatically: press Ctrl+S to keep it."
        _ui.messageBox(msg, "Seed Dropper V2")
    except Exception:
        if _ui:
            _ui.messageBox("Seed Dropper V2 auto-build failed:\n{}".format(traceback.format_exc()),
                           "Seed Dropper V2")
    finally:
        _busy = False


class _DocActivated(adsk.core.DocumentEventHandler):
    def notify(self, args):
        # Don't change the design inside the activation event itself;
        # queue a custom event so the build runs once Fusion is idle.
        try:
            _app.fireCustomEvent(EVENT_ID, "")
        except Exception:
            pass


class _CheckNow(adsk.core.CustomEventHandler):
    def notify(self, args):
        _check_and_build()


def run(context):
    global _app, _ui, _custom_event
    try:
        _app = adsk.core.Application.get()
        _ui = _app.userInterface
        _custom_event = _app.registerCustomEvent(EVENT_ID)
        h = _CheckNow()
        _custom_event.add(h)
        _handlers.append(h)
        d = _DocActivated()
        _app.documentActivated.add(d)
        _handlers.append(d)
        # The Seed Dropper design may already be open (add-in started by hand).
        _app.fireCustomEvent(EVENT_ID, "")
    except Exception:
        if _ui:
            _ui.messageBox("SeedDropperV2_AutoRun failed to start:\n{}".format(traceback.format_exc()))


def stop(context):
    global _custom_event
    try:
        for h in _handlers:
            try:
                if isinstance(h, _DocActivated):
                    _app.documentActivated.remove(h)
            except Exception:
                pass
        _handlers.clear()
        if _custom_event is not None:
            _app.unregisterCustomEvent(EVENT_ID)
            _custom_event = None
    except Exception:
        pass
