"""Starlark tokenizer and AST helpers for editing robot BUILD files."""

import ast
import os
import re
import typing

SIM_TESTS = """
# @SIM@, the simulation-only config, includes @CONFIG@ (new_subsystem
# wrote it, its manifest and these): stale manifest or broken graph fails
# `bazel test //...`.
manifest_sync_test(
    name = "sim_manifest_sync_test",
    config = "@SIM@",
    config_files = SIM_CONFIG_FILES,
    manifest = "@MANIFEST@",
)

# The graph lint of the simulation config, with its bindings.
talos_graph_test(
    name = "sim_graph_test",
    config = "@SIM@",
    data = SIM_CONFIG_FILES,
    nodes = SIM_NODES,
    # A Python node cannot load the sanitizer runtimes through ctypes.
    tags = [
        "no_asan",
        "no_tsan",
    ],
)
"""

# Starlark's tokens, as far as reading a BUILD file's loads needs them. An
# unterminated string leaves its quote to `op`, which load_statements refuses.
STARLARK_TOKEN = re.compile(r'''
    (?P<comment>\#[^\n]*)
  | (?P<string>[rRbB]{0,2}(?:"""(?:\\.|[^\\])*?"""|\'\'\'(?:\\.|[^\\])*?\'\'\'
                         |"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'))
  | (?P<name>[A-Za-z_]\w*)
  | (?P<newline>\n)
  | (?P<space>[ \t\r\f]+|\\\n)
  | (?P<op>.)
''', re.X | re.S)


class Load(typing.NamedTuple):
    start: int  # the `l` of `load`, at the start of a line
    end: int  # past the newline that ends its last line (or the file)
    module: str
    items: list  # [(local name, loaded name)]
    trailing: str  # a comment after its `)`, else ""
    plain: bool  # double-quoted and no comment inside: with_load rewrites it


def load_statements(build):
    """[Load] for each top-level load of `build`, or None when the file's
    tokens cannot be read (an unterminated string or bracket) or a load is
    in a shape other than `load("m", "a", b = "c")` with an optional comment
    after it."""
    tokens = []
    for match in STARLARK_TOKEN.finditer(build):
        if match.lastgroup == "op" and match.group() in "\"'":
            return None
        tokens.append((match.lastgroup, match.group(), match.start(),
                       match.end()))
    loads, depth, i = [], 0, 0
    while i < len(tokens):
        kind, text, start, _ = tokens[i]
        if (depth == 0 and kind == "name" and text == "load"
                and (start == 0 or build[start - 1] == "\n")):
            load = read_load(build, tokens, i)
            if load is None:
                return None
            statement, i = load
            loads.append(statement)
            continue
        if kind == "op" and text in "([{":
            depth += 1
        elif kind == "op" and text in ")]}":
            depth -= 1
            if depth < 0:
                return None
        i += 1
    return None if depth else loads


def read_load(build, tokens, i):
    """(Load, index of the token after it) for the load at tokens[i], or
    None when it is not in a shape load_statements reads."""
    start = tokens[i][2]
    significant, commented, i = [], False, i + 1
    while i < len(tokens) and tokens[i][0] in ("space", "newline"):
        i += 1
    if i == len(tokens) or tokens[i][:2] != ("op", "("):
        return None
    i += 1
    while i < len(tokens) and tokens[i][:2] != ("op", ")"):
        kind, text = tokens[i][:2]
        if kind == "comment":
            commented = True
        elif kind == "op" and text in "([{}]":
            return None
        elif kind not in ("space", "newline"):
            significant.append((kind, text))
        i += 1
    if i == len(tokens):
        return None
    i += 1
    trailing, end = "", len(build)
    while i < len(tokens):
        kind, text, _, token_end = tokens[i]
        i += 1
        if kind == "space":
            continue
        if kind == "comment" and not trailing:
            trailing = text
            continue
        if kind == "newline":
            end = token_end
            break
        return None
    groups, group = [], []
    for token in significant:
        if token == ("op", ","):
            groups.append(group)
            group = []
        else:
            group.append(token)
    if group:
        groups.append(group)

    def value(token):
        if token[0] != "string":
            return None
        try:
            literal = ast.literal_eval(token[1])
        except (SyntaxError, ValueError):
            return None
        return literal if isinstance(literal, str) else None

    if not groups or len(groups[0]) != 1 or value(groups[0][0]) is None:
        return None
    items = []
    for group in groups[1:]:
        if len(group) == 1 and value(group[0]) is not None:
            items.append((value(group[0]), value(group[0])))
        elif (len(group) == 3 and group[0][0] == "name"
              and group[1] == ("op", "=") and value(group[2]) is not None):
            items.append((group[0][1], value(group[2])))
        else:
            return None
    plain = not commented and all(
        text.startswith('"') and not text.startswith('"""')
        for kind, text in significant if kind == "string")
    return Load(start, end, value(groups[0][0]), items, trailing, plain), i


def load_order(module):
    """Buildifier's load order: @external, then //absolute, then :local."""
    return (0 if module.startswith("@") else
            1 if module.startswith("//") else 2), module


def load_item(local, name):
    return f'"{name}"' if local == name else f'{local} = "{name}"'


def header_end(build):
    """Where a first load goes in a BUILD without one: below its header (the
    leading comments up to a blank line, and a docstring), above a comment
    that belongs to the first statement."""
    at, blank, docstring, seen = 0, True, False, False
    for match in STARLARK_TOKEN.finditer(build):
        kind = match.lastgroup
        if kind == "space":
            continue
        if kind == "newline":
            if blank or docstring:
                at = match.end()
            blank, docstring = True, False
        elif kind == "comment":
            blank = False
        elif kind == "string" and blank and not seen:
            blank, docstring, seen = False, True, True
        else:
            return at
    return len(build)


def with_load(build, module, symbols):
    """`build` loading `symbols` (each (local name, loaded name)) from
    `module`, or None when a local name is already bound to something else
    or the loads cannot be read. Missing symbols join a plain load of
    `module`, sorted; else (none, or one with a comment inside or other
    quotes, which is left as it is) they get a load of their own in
    buildifier's order among the others."""
    if build is None:
        return None
    loads = load_statements(build)
    if loads is None:
        return None
    bound = {local: (load.module, name)
             for load in loads for local, name in load.items}
    missing = []
    for local, name in symbols:
        if local not in bound:
            missing.append((local, name))
        elif bound[local] != (module, name):
            return None
    if not missing:
        return build
    for load in loads:
        if load.module != module or not load.plain:
            continue
        items = sorted(load.items + missing, key=lambda item: item[0])
        trailing = f"  {load.trailing}" if load.trailing else ""
        statement = (f'load("{module}", '
                     f'{", ".join(load_item(*item) for item in items)})'
                     f"{trailing}\n")
        return build[:load.start] + statement + build[load.end:]
    statement = (f'load("{module}", '
                 f'{", ".join(load_item(*item) for item in missing)})\n')
    before = [load for load in loads
              if load_order(load.module) <= load_order(module)]
    if before:
        at = before[-1].end
    elif loads:
        at = loads[0].start
    else:
        head, rest = build[:header_end(build)], build[header_end(build):]
        if head and not head.endswith("\n\n"):
            head += "\n"
        rest = rest.lstrip("\n")
        return head + statement + ("\n" + rest if rest else "")
    head = build[:at]
    if head and not head.endswith("\n"):
        head += "\n"
    return head + statement + build[at:]


def sim_test_loads(build, talos, manifest):
    """`build` with the loads SIM_TESTS needs (`manifest` is the simulation
    manifest's path in the package), or None when they cannot be added
    without risking a file that does not parse or binds a name twice."""
    build = with_load(build, f"{talos}//talOS/build:contract.bzl",
                      [("talos_graph_test", "talos_graph_test")])
    build = with_load(build, f"{talos}//tools:sync_manifest.bzl",
                      [("manifest_sync_test", "manifest_sync_test")])
    return with_load(build, f":{manifest}",
                     [("SIM_CONFIG_FILES", "CONFIG_FILES"),
                      ("SIM_NODES", "NODES")])


def str_const(node):
    """Return the string value of an `ast.Constant`, else None."""
    return (node.value if isinstance(node, ast.Constant)
            and isinstance(node.value, str) else None)


def find_calls(tree, func_name):
    """Yield every `ast.Call` to bare identifier `func_name` in `tree`."""
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call)
                and isinstance(node.func, ast.Name)
                and node.func.id == func_name):
            yield node


def find_build_file(directory):
    """Path to `BUILD.bazel` or `BUILD` in `directory`, or None."""
    for name in ("BUILD.bazel", "BUILD"):
        path = os.path.join(directory, name)
        if os.path.isfile(path):
            return path
    return None


def ast_span(text, node):
    """Character (start, end) of `node` in `text` (AST columns are UTF-8
    byte offsets)."""
    lines = text.splitlines(keepends=True)
    starts = [0]
    for line in lines:
        starts.append(starts[-1] + len(line))

    def offset(lineno, col_offset):
        prefix = lines[lineno - 1].encode("utf-8")[:col_offset].decode("utf-8")
        return starts[lineno - 1] + len(prefix)

    return (offset(node.lineno, node.col_offset),
            offset(node.end_lineno, node.end_col_offset))


def list_name_refs(expr, name):
    """Every `ast.Name(id=name)` operand in a `+`-concatenation."""
    if isinstance(expr, ast.Name):
        return [expr] if expr.id == name else []
    if isinstance(expr, ast.BinOp) and isinstance(expr.op, ast.Add):
        return (list_name_refs(expr.left, name)
                + list_name_refs(expr.right, name))
    return []


def retarget_talos_sim(build, old_config, new_config, old_manifest):
    """Point a root BUILD's `talos_sim(name = "sim", ...)` from `old_config`
    (with `CONFIG_FILES` and `NODES` loaded from `old_manifest`) to
    `new_config`, `SIM_CONFIG_FILES` and `SIM_NODES`, preserving any extra
    entries and formatting. Returns `build` unchanged when `talos_sim` is
    absent, non-literal, ambiguous, or has a custom layout."""
    loads = load_statements(build)
    if loads is None:
        return build
    bound = {local: (load.module, name)
             for load in loads for local, name in load.items}
    manifest_modules = {f":{old_manifest}", f"//:{old_manifest}"}
    if (bound.get("CONFIG_FILES") not in {(m, "CONFIG_FILES")
                                          for m in manifest_modules}
            or bound.get("NODES") not in {(m, "NODES")
                                          for m in manifest_modules}
            or "SIM_CONFIG_FILES" not in bound
            or "SIM_NODES" not in bound):
        return build
    try:
        module = ast.parse(build)
    except SyntaxError:
        return build
    sims = []
    for node in find_calls(module, "talos_sim"):
        keywords = {k.arg: k.value for k in node.keywords if k.arg is not None}
        if str_const(keywords.get("name")) == "sim":
            sims.append(node)
    if len(sims) != 1:
        return build
    call = sims[0]
    if not any(isinstance(stmt, ast.Expr) and stmt.value is call
               for stmt in module.body):
        return build
    if call.args or any(k.arg is None for k in call.keywords):
        return build
    keywords = {k.arg: k.value for k in call.keywords}
    config_node = keywords.get("config")
    data_node = keywords.get("data")
    nodes_node = keywords.get("nodes")
    label = str_const(config_node)
    if label is None or data_node is None or nodes_node is None:
        return build
    for prefix in ("//:", ":", ""):
        if label == prefix + old_config:
            break
    else:
        return build
    cfg_start, cfg_end = ast_span(build, config_node)
    cfg_raw = build[cfg_start:cfg_end]
    if cfg_raw not in (f'"{label}"', f"'{label}'"):
        return build
    quote = cfg_raw[0]
    data_refs = list_name_refs(data_node, "CONFIG_FILES")
    nodes_refs = list_name_refs(nodes_node, "NODES")
    if (len(data_refs) != 1 or len(nodes_refs) != 1
            or sum(1 for n in ast.walk(data_node)
                   if isinstance(n, ast.Name) and n.id == "CONFIG_FILES") != 1
            or sum(1 for n in ast.walk(nodes_node)
                   if isinstance(n, ast.Name) and n.id == "NODES") != 1
            or any(isinstance(n, ast.Name) and n.id == "SIM_CONFIG_FILES"
                   for n in ast.walk(data_node))
            or any(isinstance(n, ast.Name) and n.id == "SIM_NODES"
                   for n in ast.walk(nodes_node))):
        return build
    data_start, data_end = ast_span(build, data_refs[0])
    nodes_start, nodes_end = ast_span(build, nodes_refs[0])
    if (build[data_start:data_end] != "CONFIG_FILES"
            or build[nodes_start:nodes_end] != "NODES"):
        return build
    edits = [
        (cfg_start, cfg_end, f"{quote}{prefix}{new_config}{quote}"),
        (data_start, data_end, "SIM_CONFIG_FILES"),
        (nodes_start, nodes_end, "SIM_NODES"),
    ]
    edits.sort(key=lambda edit: edit[0], reverse=True)
    for start, end, replacement in edits:
        build = build[:start] + replacement + build[end:]
    return build
