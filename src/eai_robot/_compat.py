"""Forward one legacy leaf module without loading its siblings."""
import importlib
import runpy
import sys


def redirect(name, target):
    if name == "__main__":
        runpy.run_module(target, run_name=name, alter_sys=True)
    else:
        sys.modules[name] = importlib.import_module(target)
