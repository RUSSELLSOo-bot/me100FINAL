# tests/runner.py
# -----------------------------------------------------------------------------
# Tiny test runner that works on both MicroPython and a PC (no pytest).
# Also contains the sys.path fix so test files can be run directly.
# -----------------------------------------------------------------------------

import sys


def add_project_root():
    """On a PC, make 'common' and 'wheel' importable when a file inside
    tests/ or simulation/ is run directly. On the ESP32 the project lives in
    the filesystem root, which is already on sys.path, so this does nothing."""
    try:
        import os
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if root not in sys.path:
            sys.path.insert(0, root)
    except (ImportError, AttributeError, NameError):
        pass


def quiet(*args):
    pass


def run(title, tests):
    print("=" * 60)
    print(title)
    print("=" * 60)
    passed = 0
    failed = 0
    for fn in tests:
        name = fn.__name__
        try:
            fn()
            passed += 1
            print("  PASS  " + name)
        except AssertionError as e:
            failed += 1
            print("  FAIL  %s: %s" % (name, e))
        except Exception as e:
            failed += 1
            print("  ERROR %s: %r" % (name, e))
    print("-" * 60)
    print("%d passed, %d failed" % (passed, failed))
    return failed == 0


def step(system, clock, ms, dt=10):
    """Advance a simulated system by ms milliseconds in dt-ms loop passes."""
    end = clock.now() + ms
    while clock.now() < end:
        clock.advance(dt)
        system.tick(clock.now())
