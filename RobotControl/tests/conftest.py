"""pytest bootstrap: make ``robotcontrol`` importable even without the editable install
(the directory is named RobotControl but the package is robotcontrol)."""

from __future__ import annotations

import importlib.util
import inspect
import itertools
import re
import sys
import traceback
from pathlib import Path

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def _bootstrap() -> None:
    try:
        import robotcontrol  # noqa: F401

        return
    except ImportError:
        pass
    spec = importlib.util.spec_from_file_location(
        "robotcontrol", PACKAGE_ROOT / "__init__.py", submodule_search_locations=[str(PACKAGE_ROOT)]
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules["robotcontrol"] = mod
    spec.loader.exec_module(mod)


_bootstrap()


# ---------------------------------------------------------------------------------------------- consolidated checks
# The test-tier caps (Unit <= 100, Integration <= 50 collected items) are met by grouping related checks into one
# collected test per behaviour. Each check keeps its original body (``check_*``) and still gets FRESH function-scoped
# state, exactly as if it were its own test: its own tmp_path, its own monkeypatch (undone after it), and its own copy
# of any plain (undecorated) module-level fixture function it names, e.g. ``svc(tmp_path, monkeypatch)``. Module-scoped
# ``@pytest.fixture``s are shared, as before. ``@pytest.mark.parametrize`` on a check is a case table (stacked marks
# multiply) and ``@pytest.mark.skipif`` skips that check. Every check runs; failures are reported together by name.


_BUILTINS = ("tmp_path", "monkeypatch", "tmp_path_factory", "request", "capsys")


def _skip_reason(marks) -> str:
    for m in marks:
        if m.name == "skipif" and (m.args[0] if m.args else m.kwargs.get("condition")):
            return m.kwargs.get("reason", "skipif")
        if m.name == "skip":
            return m.kwargs.get("reason", m.args[0] if m.args else "skip")
    return ""


def _cases(fn):
    """[(label, {arg: value}, skip_reason)] from the check's parametrize marks (one case when it has none)."""
    tables = []
    for m in getattr(fn, "pytestmark", []):
        if m.name != "parametrize":
            continue
        names, values = m.args[0], m.args[1]
        names = [n.strip() for n in names.split(",")] if isinstance(names, str) else list(names)
        rows = []
        for v in values:
            marks = list(getattr(v, "marks", ()))
            v = v.values if hasattr(v, "values") and hasattr(v, "marks") else v
            vals = v if len(names) > 1 else (v,)
            rows.append((dict(zip(names, vals)), _skip_reason(marks)))
        tables.append(rows)
    out = []
    for combo in itertools.product(*tables) if tables else [()]:
        args, skip = {}, ""
        for a, s in combo:
            args.update(a)
            skip = skip or s
        label = ",".join(f"{k}={v!r}" for k, v in args.items())
        out.append((f"{fn.__name__}[{label}]" if label else fn.__name__, args, skip))
    return out


class _Scope:
    """Fresh function-scoped values for one check run; generator fixtures are torn down in reverse order."""

    def __init__(self, request, label: str):
        self.request, self.label, self.values, self.teardown = request, label, {}, []
        self.mp = pytest.MonkeyPatch()

    def get(self, name: str, module):
        if name in self.values:
            return self.values[name]
        if name == "tmp_path":
            v = self.request.getfixturevalue("tmp_path_factory").mktemp(re.sub(r"[^\w]+", "_", self.label)[:40])
        elif name == "monkeypatch":
            v = self.mp
        elif name in _BUILTINS:
            v = self.request.getfixturevalue(name)
        else:
            factory = getattr(module, name, None)
            if inspect.isfunction(factory) and not hasattr(factory, "_pytestfixturefunction"):
                v = factory(*[self.get(p, module) for p in inspect.signature(factory).parameters])
                if inspect.isgenerator(v):
                    gen, v = v, next(v)
                    self.teardown.append(gen)
            else:
                v = self.request.getfixturevalue(name)  # a module-scoped @pytest.fixture
        self.values[name] = v
        return v

    def close(self) -> None:
        for gen in reversed(self.teardown):
            for _ in gen:
                pass
        self.mp.undo()


@pytest.fixture
def checks(request):
    """``checks(check_a, check_b, ...)``: run each check (every parametrize case) with fresh fixtures."""

    def run(*fns):
        module, failures, skipped, ran = request.module, [], [], 0
        for fn in fns:
            params = list(inspect.signature(fn).parameters)
            base_skip = _skip_reason(getattr(fn, "pytestmark", []))
            for label, args, skip in _cases(fn):
                if base_skip or skip:
                    skipped.append(f"{label}: {base_skip or skip}")
                    continue
                scope = _Scope(request, label)
                try:
                    fn(**{p: args[p] if p in args else scope.get(p, module) for p in params})
                    ran += 1
                except pytest.skip.Exception as e:
                    skipped.append(f"{label}: {e.msg}")
                except Exception:
                    failures.append(f"--- {label}\n{traceback.format_exc()}")
                finally:
                    scope.close()
        if skipped:
            print("skipped checks:\n  " + "\n  ".join(skipped))
        if failures:
            pytest.fail(f"{len(failures)} check(s) failed:\n" + "\n".join(failures), pytrace=False)
        if not ran and skipped:
            pytest.skip("; ".join(skipped))

    return run
