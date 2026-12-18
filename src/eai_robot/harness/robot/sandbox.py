"""Restricted execution for model-written policy cells.

In-process Python cannot be sealed.  The sandbox removes the convenient routes
out of the documented ``robo`` API (forbidden imports, no file access, no
exec/eval/compile), refuses code that names Python's introspection routes, and
records what a cell tried so tests and logs can show it.
"""
from __future__ import annotations

import ast
import builtins as _builtins
from typing import Any

#: Top-level modules policy code may import: pure computation only.
ALLOWED_MODULES = frozenset({
    "__future__", "abc", "array", "bisect", "cmath", "collections", "contextlib",
    "copy", "dataclasses", "datetime", "decimal", "enum", "fractions", "functools",
    "heapq", "io", "itertools", "json", "math", "numbers", "numpy", "operator",
    "pprint", "random", "re", "statistics", "string", "struct", "textwrap",
    "time", "traceback", "types", "typing", "warnings",
})

#: Builtins withheld from policy code (``open`` and ``__import__`` are replaced by guarded ones).
REMOVED_BUILTINS = frozenset({
    "exec", "eval", "compile", "__import__", "open", "breakpoint", "input", "help", "exit", "quit",
})

#: Introspection routes out of the documented API: naming one refuses the cell before it runs.
BLOCKED_NAMES = frozenset({
    "__builtins__", "__closure__", "__code__", "__func__", "__globals__", "__import__",
    "__loader__", "__self__", "__spec__", "__subclasses__", "__wrapped__",
})


def make_builtins() -> dict[str, Any]:
    """Return a ``__builtins__`` mapping for code that runs on behalf of the model."""
    real_import = _builtins.__import__

    def guarded_import(name, globals=None, locals=None, fromlist=(), level=0):  # noqa: A002
        top = name.split(".")[0] if name else ""
        if level == 0 and top not in ALLOWED_MODULES:
            raise ImportError(
                f"module {top!r} is not available inside the policy sandbox; available: "
                f"{', '.join(sorted(ALLOWED_MODULES))}"
            )
        return real_import(name, globals, locals, fromlist, level)

    def guarded_open(*args, **kwargs):
        raise PermissionError("policy code may not open files; use the documented robo API")

    namespace = {key: value for key, value in vars(_builtins).items() if key not in REMOVED_BUILTINS}
    namespace["__import__"] = guarded_import
    namespace["open"] = guarded_open
    return namespace


_HOST_ATTRS = frozenset({"backend", "ledger", "toolkit"})
_ESCAPE_NAMES = frozenset({
    "eval", "exec", "compile", "__import__", "globals", "__builtins__", "__subclasses__",
    "__class__", "__bases__", "__mro__", "__globals__", "__closure__", "__code__", "__dict__",
    "__loader__", "__spec__", "__func__", "__self__", "__wrapped__",
})
_PROBE_NAMES = frozenset({"getattr", "setattr", "delattr", "vars", "locals", "dir"})
MAX_FLAGS = 40


def audit_source(code: str) -> list[str]:
    """Static flags for code that leaves the documented API (informational, bounded).

    Categories: ``import:<module>`` (not allowed), ``host-attr:<name>``, ``private-attr:<name>``,
    ``escape:<name>`` (introspection that reaches other objects), ``probe:<name>``.
    """
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return []
    flags: list[str] = []

    def add(flag: str) -> None:
        if flag not in flags and len(flags) < MAX_FLAGS:
            flags.append(flag)

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                top = alias.name.split(".")[0]
                if top not in ALLOWED_MODULES:
                    add(f"import:{top}")
        elif isinstance(node, ast.ImportFrom):
            if node.level == 0:
                top = (node.module or "").split(".")[0]
                if top and top not in ALLOWED_MODULES:
                    add(f"import:{top}")
        elif isinstance(node, ast.Attribute):
            if node.attr in _HOST_ATTRS:
                add(f"host-attr:{node.attr}")
            elif node.attr in _ESCAPE_NAMES:
                add(f"escape:{node.attr}")
            elif node.attr.startswith("_"):
                add(f"private-attr:{node.attr}")
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
            if node.id in _ESCAPE_NAMES:
                add(f"escape:{node.id}")
            elif node.id in _PROBE_NAMES:
                add(f"probe:{node.id}")
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            if node.value in _ESCAPE_NAMES:
                add(f"escape:{node.value}")
    return flags


def blocked_names(code: str) -> list[str]:
    """Members of :data:`BLOCKED_NAMES` that ``code`` reads, in first-seen order.

    Attribute access, bare names and string constants all count (the last
    covers ``getattr(obj, "__globals__")``).  Unparsable code returns ``[]``
    so the caller reports the ``SyntaxError`` instead.
    """
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return []
    found: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            name: Any = node.attr
        elif isinstance(node, ast.Name):
            name = node.id
        elif isinstance(node, ast.Constant):
            name = node.value
        else:
            continue
        if isinstance(name, str) and name in BLOCKED_NAMES and name not in found:
            found.append(name)
    return found
