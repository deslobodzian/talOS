"""Compare the C ABI in node_api.h with its ctypes mirror, without loading it.

Checks the version, every exported function's restype and argtypes (types,
not only counts), every ABI struct's ctypes mirror (field names, order and
types), every TALOS_* enum/#define value against _abi.py, that
every Python IntEnum across talos (__init__.py, devices.py, mechanisms.py)
takes each member from _abi.<PREFIX>_*, and that every talos/*.py module stays
within the talOS/node_api C ABI boundary (REQ-CONTRACT-15).
"""

import ast
import os
from pathlib import Path
import re
import unittest

from python.runfiles import runfiles

# C type (after normalization) -> the ctypes expression _abi.py must use.
_SCALARS = {
    "int8_t": "c_int8", "uint8_t": "c_uint8", "int16_t": "c_int16",
    "int32_t": "c_int32", "int64_t": "c_int64", "uint32_t": "c_uint32",
    "uint64_t": "c_uint64", "double": "c_double", "float": "c_float",
    "char": "c_char", "char*": "c_char_p", "void": "None", "void*": "c_void_p",
    "TalosCallback": "CALLBACK", "TalosMessageCallback": "MESSAGE_CALLBACK",
    "TalosFactory": "FACTORY",
    # Opaque handles pass as c_void_p.
    "TalosNode*": "c_void_p", "TalosSim*": "c_void_p",
    "TalosSimHardware*": "c_void_p",
}
# A const input buffer may also be bytes (c_char_p).
_ALSO_ACCEPTED = {("void*", "c_char_p")}


def _ctypes_of(c_type, structs=frozenset()):
    """(normalized C type, the ctypes expression _abi.py must use). `structs`
    names the header's struct typedefs, which _abi.py mirrors by value as the
    class of the same name without the Talos prefix."""
    c_type = re.sub(r"\bconst\b", "", c_type)
    c_type = re.sub(r"\s+", "", c_type)
    if c_type in _SCALARS:
        return c_type, _SCALARS[c_type]
    if c_type in structs:
        return c_type, c_type[len("Talos"):]
    if c_type.endswith("*"):
        pointee = c_type[:-1]
        if pointee.startswith("Talos"):
            return c_type, f"_P({pointee[len('Talos'):]})"
        return c_type, f"_P({_ctypes_of(pointee, structs)[1]})"
    raise AssertionError(f"no ctypes mapping for C type {c_type!r}")


def _header_structs(header):
    """{struct name: [(field, C type, ctypes expression)]} for every
    `typedef struct Talos<X> {...} Talos<X>;` in comment-free header text,
    in declaration order. An array field maps to `<element> * <length>`, a
    TALOS_<N> length to the _abi.py constant <N>. Fails on a declaration it
    cannot read and on a C type it has no mapping for, naming both."""
    bodies = {}
    for match in re.finditer(
            r"typedef\s+struct\s+(Talos\w+)\s*\{([^{}]*)\}\s*(\w+)\s*;",
            header):
        name, body, alias = match.groups()
        if alias != name:
            raise AssertionError(f"typedef struct {name} is named {alias}")
        if name in bodies:
            raise AssertionError(f"struct {name} declared twice")
        bodies[name] = body
    names = frozenset(bodies)
    structs = {}
    for name, body in bodies.items():
        fields = []
        for declaration in body.split(";"):
            declaration = " ".join(declaration.split())
            if not declaration:
                continue
            match = re.fullmatch(r"(.*?[\s*])(\w+)\s*(?:\[\s*(\w+)\s*\])?",
                                 declaration)
            if not match or "," in declaration:
                raise AssertionError(
                    f"{name}: cannot read field declaration {declaration!r}")
            c_type, field, length = match.groups()
            try:
                c_type, expected = _ctypes_of(c_type, names)
            except AssertionError as error:
                raise AssertionError(f"{name}.{field}: {error}") from None
            if length is not None:
                if length.startswith("TALOS_"):
                    length = length[len("TALOS_"):]
                expected = f"{expected} * {length}"
                c_type = f"{c_type}[{length}]"
            fields.append((field, c_type, expected))
        structs[name] = fields
    return structs


def _python_structs(abi_tree):
    """{Talos<X>: [(field, ctypes expression)]} for every ctypes.Structure
    class in _abi.py, the expression spelled as the header mapping spells it
    (ctypes.POINTER as _P, ctypes.c_* as c_*)."""
    structs = {}
    for statement in abi_tree.body:
        if not isinstance(statement, ast.ClassDef):
            continue
        if not any(ast.unparse(base) == "ctypes.Structure"
                   for base in statement.bases):
            continue
        fields = None
        for item in statement.body:
            targets = [ast.unparse(t) for t in getattr(item, "targets", [])]
            if isinstance(item, ast.Assign) and targets == ["_fields_"]:
                fields = item.value
        name = "Talos" + statement.name
        if not isinstance(fields, ast.List):
            raise AssertionError(f"{statement.name}._fields_ is not a list")
        entries = []
        for entry in fields.elts:
            if not (isinstance(entry, ast.Tuple) and len(entry.elts) == 2
                    and isinstance(entry.elts[0], ast.Constant)):
                raise AssertionError(
                    f"{statement.name}._fields_ entry {ast.unparse(entry)}")
            expression = ast.unparse(entry.elts[1])
            expression = expression.replace("ctypes.POINTER(", "_P(")
            expression = re.sub(r"\bctypes\.(c_\w+)", r"\1", expression)
            entries.append((entry.elts[0].value, expression))
        structs[name] = entries
    return structs


def _struct_mismatches(header_structs, python_structs):
    """Every difference between the header's structs and _abi.py's mirrors,
    one line each naming the struct and field."""
    problems = []
    for name in sorted(header_structs.keys() - python_structs.keys()):
        problems.append(f"{name}: in node_api.h, no ctypes.Structure "
                        f"{name[len('Talos'):]} in _abi.py")
    for name in sorted(python_structs.keys() - header_structs.keys()):
        problems.append(f"{name[len('Talos'):]}: in _abi.py, no typedef "
                        f"struct {name} in node_api.h")
    for name in sorted(header_structs.keys() & python_structs.keys()):
        header_fields = header_structs[name]
        python_fields = python_structs[name]
        header_names = [field for field, _, _ in header_fields]
        python_names = [field for field, _ in python_fields]
        if header_names != python_names:
            problems.append(f"{name}: fields {header_names} in node_api.h, "
                            f"{python_names} in _abi.py")
            continue
        for (field, c_type, expected), (_, actual) in zip(header_fields,
                                                          python_fields):
            if expected != actual and (c_type, actual) not in _ALSO_ACCEPTED:
                problems.append(f"{name}.{field}: {c_type} in node_api.h "
                                f"needs {expected}, _abi.py has {actual}")
    return problems


def _parameter_type(parameter):
    # Drop the parameter name: the last identifier unless the text is a bare
    # type (one token, or ending in '*').
    parameter = parameter.strip()
    match = re.fullmatch(r"(.*?[\s*])(\w+)", parameter)
    return match.group(1) if match else parameter


def _header_constants(header):
    constants = {}
    for match in re.finditer(r"\bTALOS_(\w+)\s*=\s*([^,}\n]+)", header):
        constants[match.group(1)] = _value(
            ast.parse(match.group(2).strip(), mode="eval").body)
    for match in re.finditer(r"^#define\s+TALOS_(\w+)\s+(\d+)\s*$", header,
                             re.MULTILINE):
        constants[match.group(1)] = int(match.group(2))
    return constants


def _value(node):
    # Integer literals and shifts such as 1 << 3; no names or calls.
    for child in ast.walk(node):
        if isinstance(child, (ast.Name, ast.Call, ast.Attribute)):
            raise AssertionError(f"not a literal: {ast.unparse(node)}")
    return eval(compile(ast.Expression(node), "<abi>", "eval"),  # noqa: S307
                {"__builtins__": {}})


# Every IntEnum across talos/*.py and the TALOS_<PREFIX>* family in node_api.h
# its members must bind from _abi.
_ENUM_PREFIXES = {
    ("TALOS_ABI_INIT", "Wake"): "WAKE_",
    ("TALOS_ABI_DEVICES", "Mode"): "MODE_",
    ("TALOS_ABI_DEVICES", "LedMode"): "LED_MODE_",
    ("TALOS_ABI_DEVICES", "Alliance"): "ALLIANCE_",
    ("TALOS_ABI_DEVICES", "MatchType"): "MATCH_TYPE_",
    ("TALOS_ABI_DEVICES", "ArmingInputKind"): "ARMING_INPUT_",
    ("TALOS_ABI_DYNAMIC_ACTIONS", "DynamicCompareOp"): "DYNAMIC_COMPARE_",
    ("TALOS_ABI_MECHANISMS", "PositionPhase"): "POSITION_PHASE_",
    ("TALOS_ABI_MECHANISMS", "PositionFault"): "POSITION_FAULT_",
    ("TALOS_ABI_MECHANISMS", "VelocityPhase"): "VELOCITY_PHASE_",
    ("TALOS_ABI_MECHANISMS", "RollerCommand"): "ROLLER_COMMAND_",
    ("TALOS_ABI_MECHANISMS", "RollerPhase"): "ROLLER_PHASE_",
}


def _is_int_enum(node):
    for base in node.bases:
        if isinstance(base, ast.Name) and base.id == "IntEnum":
            return True
        if isinstance(base, ast.Attribute) and base.attr == "IntEnum":
            return True
    return False


# The boundary of REQ-CONTRACT-15: Python reaches talOS only through
# talOS/node_api and reimplements no wire format, transport, or OS IPC
# boundary. The package reads no file and no memory of its own (the C ABI
# does), so file and buffer reads (array, io, pathlib, pickle, os beyond its
# path and environment helpers, calls to open and memoryview, ctypes and int
# buffer constructors) are refused like a transport import: each is how a
# module would read a shared-memory slot or decode a wire buffer itself.
# This is a tripwire for accidents, not a sandbox: a name built at run time
# (getattr(os, "pre" + "ad")) or a module reached through another module's
# attributes passes it.
_FORBIDDEN_IMPORTS = frozenset({
    "socket",
    "_socket",
    "mmap",
    "multiprocessing",
    "select",
    "selectors",
    "fcntl",
    "zlib",
    "binascii",
    "asyncio",
    "http",
    "urllib",
    "subprocess",
    "posix_ipc",
    "_struct",
    "_ctypes",
    "array",
    "io",
    "_io",
    "pathlib",
    "pickle",
    "marshal",
    "posix",
    "nt",
    "builtins",
})
# os is imported for its path and environment helpers only.
_OS_ALLOWED = frozenset({"path", "environ", "getenv", "fspath", "sep"})
_FORBIDDEN_BUILTINS = frozenset({"open", "memoryview"})
# Constructors that read a buffer or an address into a Python value.
_FORBIDDEN_BUFFER_ATTRS = frozenset({
    "from_buffer",
    "from_buffer_copy",
    "from_address",
    "from_bytes",
    "frombuffer",
})
_DYNAMIC_IMPORT_SYMBOLS = frozenset({"__import__", "import_module"})
_DYNAMIC_EXEC_SYMBOLS = frozenset({"eval", "exec"})
_DYNAMIC_SYMBOLS = _DYNAMIC_IMPORT_SYMBOLS | _DYNAMIC_EXEC_SYMBOLS
_CTYPES_DLL_SYMBOLS = frozenset({
    "CDLL",
    "cdll",
    "PyDLL",
    "pydll",
    "WinDLL",
    "windll",
    "OleDLL",
    "oledll",
    "LibraryLoader",
})
# Relative paths under talOS/python/talos/ granted narrow exceptions.
_STRUCT_ALLOWED = frozenset({"_messages.py", "parity.py"})
_CDLL_ALLOWED = frozenset({"_abi.py", "__init__.py"})
_IMPORTLIB_UTIL_ALLOWED = frozenset({"__init__.py"})


def _check_python_abi_boundary(rel_path, source):
    """Return boundary violations for one talOS/python/talos/ module."""
    tree = ast.parse(source, filename=rel_path)
    violations = []
    os_names = {alias.asname or "os"
                for node in ast.walk(tree) if isinstance(node, ast.Import)
                for alias in node.names
                if alias.name == "os" or alias.name.startswith("os.")}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                name = alias.name
                root = name.split(".", 1)[0]
                if root in _FORBIDDEN_IMPORTS:
                    violations.append(
                        f"{rel_path}:{node.lineno}: forbidden import {name!r}")
                elif root == "struct" and rel_path not in _STRUCT_ALLOWED:
                    violations.append(
                        f"{rel_path}:{node.lineno}: struct import is only "
                        f"allowed in {sorted(_STRUCT_ALLOWED)}")
                elif root == "importlib":
                    if not (rel_path in _IMPORTLIB_UTIL_ALLOWED
                            and name == "importlib.util"):
                        violations.append(
                            f"{rel_path}:{node.lineno}: forbidden importlib "
                            f"import {name!r}")
                elif ((name == "ctypes.util"
                       or name.startswith("ctypes.util."))
                      and rel_path not in _CDLL_ALLOWED):
                    violations.append(
                        f"{rel_path}:{node.lineno}: ctypes.util is only "
                        f"allowed in {sorted(_CDLL_ALLOWED)}")
        elif isinstance(node, ast.ImportFrom):
            for alias in node.names:
                if alias.name in _DYNAMIC_SYMBOLS:
                    violations.append(
                        f"{rel_path}:{node.lineno}: forbidden dynamic "
                        f"import/exec symbol {alias.name!r}")
            if node.level == 0 and node.module:
                mod = node.module
                root = mod.split(".", 1)[0]
                if mod == "os":
                    for alias in node.names:
                        if alias.name not in _OS_ALLOWED:
                            violations.append(
                                f"{rel_path}:{node.lineno}: os "
                                f"{alias.name!r} is not one of "
                                f"{sorted(_OS_ALLOWED)}")
                elif root in _FORBIDDEN_IMPORTS:
                    violations.append(
                        f"{rel_path}:{node.lineno}: forbidden import from "
                        f"{mod!r}")
                elif root == "struct" and rel_path not in _STRUCT_ALLOWED:
                    violations.append(
                        f"{rel_path}:{node.lineno}: struct import is only "
                        f"allowed in {sorted(_STRUCT_ALLOWED)}")
                elif root == "importlib":
                    if not (rel_path in _IMPORTLIB_UTIL_ALLOWED
                            and mod == "importlib.util"):
                        violations.append(
                            f"{rel_path}:{node.lineno}: forbidden importlib "
                            f"import from {mod!r}")
                    else:
                        for alias in node.names:
                            if alias.name == "*":
                                violations.append(
                                    f"{rel_path}:{node.lineno}: star import "
                                    f"from {mod!r} is forbidden")
                elif root == "ctypes" and rel_path not in _CDLL_ALLOWED:
                    if mod == "ctypes.util" or mod.startswith("ctypes.util."):
                        violations.append(
                            f"{rel_path}:{node.lineno}: ctypes.util is only "
                            f"allowed in {sorted(_CDLL_ALLOWED)}")
                    for alias in node.names:
                        if (alias.name == "*"
                                or alias.name in _CTYPES_DLL_SYMBOLS):
                            violations.append(
                                f"{rel_path}:{node.lineno}: ctypes "
                                f"{alias.name!r} is only allowed in "
                                f"{sorted(_CDLL_ALLOWED)}")
        elif isinstance(node, ast.Name):
            if node.id in _DYNAMIC_SYMBOLS:
                violations.append(
                    f"{rel_path}:{node.lineno}: forbidden dynamic "
                    f"import/exec reference {node.id!r}")
        elif isinstance(node, ast.Attribute):
            if (isinstance(node.value, ast.Name)
                    and node.value.id in os_names
                    and node.attr not in _OS_ALLOWED):
                violations.append(
                    f"{rel_path}:{node.lineno}: os.{node.attr} is not one "
                    f"of {sorted(_OS_ALLOWED)}")
            elif node.attr in _FORBIDDEN_BUFFER_ATTRS:
                violations.append(
                    f"{rel_path}:{node.lineno}: forbidden buffer read "
                    f"{node.attr!r}")
            elif node.attr in _DYNAMIC_SYMBOLS:
                violations.append(
                    f"{rel_path}:{node.lineno}: forbidden dynamic "
                    f"import/exec attribute {node.attr!r}")
            elif (node.attr in _CTYPES_DLL_SYMBOLS
                  and rel_path not in _CDLL_ALLOWED):
                violations.append(
                    f"{rel_path}:{node.lineno}: ctypes {node.attr!r} is only "
                    f"allowed in {sorted(_CDLL_ALLOWED)}")
            elif node.attr == "struct" and rel_path not in _STRUCT_ALLOWED:
                violations.append(
                    f"{rel_path}:{node.lineno}: struct attribute access is "
                    f"only allowed in {sorted(_STRUCT_ALLOWED)}")
        elif isinstance(node, ast.Call):
            func = node.func
            # A call, not a reference: isinstance(data, memoryview) reads
            # nothing.
            if isinstance(func, ast.Name) and func.id in _FORBIDDEN_BUILTINS:
                violations.append(
                    f"{rel_path}:{node.lineno}: forbidden builtin call "
                    f"{func.id!r}")
            is_getattr = ((isinstance(func, ast.Name) and func.id == "getattr")
                          or (isinstance(func, ast.Attribute)
                              and func.attr == "getattr"))
            if (is_getattr and len(node.args) >= 2
                    and isinstance(node.args[1], ast.Constant)
                    and isinstance(node.args[1].value, str)):
                attr = node.args[1].value
                target = node.args[0]
                if (isinstance(target, ast.Name) and target.id in os_names
                        and attr not in _OS_ALLOWED):
                    violations.append(
                        f"{rel_path}:{node.lineno}: getattr(os, {attr!r}) "
                        f"is not one of {sorted(_OS_ALLOWED)}")
                elif attr in _DYNAMIC_SYMBOLS:
                    violations.append(
                        f"{rel_path}:{node.lineno}: forbidden "
                        f"getattr({attr!r})")
                elif (attr in _CTYPES_DLL_SYMBOLS
                      and rel_path not in _CDLL_ALLOWED):
                    violations.append(
                        f"{rel_path}:{node.lineno}: getattr({attr!r}) is only "
                        f"allowed in {sorted(_CDLL_ALLOWED)}")
                elif attr == "struct" and rel_path not in _STRUCT_ALLOWED:
                    violations.append(
                        f"{rel_path}:{node.lineno}: getattr('struct') is only "
                        f"allowed in {sorted(_STRUCT_ALLOWED)}")
                elif attr in _FORBIDDEN_BUFFER_ATTRS | _FORBIDDEN_BUILTINS:
                    violations.append(
                        f"{rel_path}:{node.lineno}: forbidden "
                        f"getattr({attr!r})")
    return violations


_LOCAL_ABI_INCLUDE_RE = re.compile(
    r'^\s*#include\s+"talOS/node_api/([^"]+)"\s*$', re.MULTILINE
)


def _read_abi_header(path: Path) -> str:
    """Read umbrella `node_api.h`, recursively expanding sibling C ABI headers
    into a single `extern "C" { ... }` view for parity parsing."""
    seen: set[Path] = set()
    chunks: list[str] = []

    def _visit(current: Path) -> None:
        resolved = current.resolve()
        if resolved in seen:
            return
        seen.add(resolved)
        text = current.read_text()
        for inc in _LOCAL_ABI_INCLUDE_RE.findall(text):
            _visit(current.parent / inc)
        # Strip #pragma/#include directives and per-header extern "C" guards so
        # the flattened header keeps a single top-level extern "C" block.
        inner = re.sub(r"^\s*#(?:pragma|include)\b[^\n]*$", "", text,
                       flags=re.MULTILINE)
        inner = re.sub(
            r'#ifdef\s+__cplusplus\s*\n\s*extern\s+"C"\s*\{\s*\n\s*#endif',
            "",
            inner,
        )
        inner = re.sub(
            r"#ifdef\s+__cplusplus\s*\n\s*\}[^\n]*\n\s*#endif",
            "",
            inner,
        )
        chunks.append(inner)

    _visit(path)
    return 'extern "C" {\n' + "\n".join(chunks) + "\n}\n"


class ApiParityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        files = runfiles.Create()
        read = lambda key: Path(files.Rlocation(os.environ[key])).read_text()
        cls.raw_header = _read_abi_header(
            Path(files.Rlocation(os.environ["TALOS_ABI_HEADER"]))
        )
        cls.abi_tree = ast.parse(read("TALOS_ABI_PYTHON"))
        cls.module_trees = {
            key: ast.parse(read(key))
            for key in ("TALOS_ABI_INIT", "TALOS_ABI_DEVICES",
                        "TALOS_ABI_DYNAMIC_ACTIONS", "TALOS_ABI_MECHANISMS")
        }
        cls.talos_sources = {}
        raw_srcs = os.environ["TALOS_PY_SRCS"].split(":")
        for rlocation in raw_srcs:
            if not rlocation:
                continue
            _, sep, rel_path = rlocation.partition("/talOS/python/talos/")
            if not sep:
                raise AssertionError(
                    f"unexpected talos source rlocation: {rlocation!r}")
            cls.talos_sources[rel_path] = Path(
                files.Rlocation(rlocation)).read_text()
        cls.header = re.sub(r"/\*.*?\*/|//[^\n]*", "", cls.raw_header,
                            flags=re.DOTALL)

    def _abi_assignments(self):
        values = {}
        for statement in self.abi_tree.body:
            if isinstance(statement, ast.Assign):
                for target in statement.targets:
                    if isinstance(target, ast.Name):
                        values[target.id] = statement.value
        return values

    # REQ-CONTRACT-13: the Python ABI table matches node_api.h
    def test_functions_version_and_types(self):
        assignments = self._abi_assignments()
        version = ast.literal_eval(assignments["_EXPECTED_ABI_VERSION"])
        bindings = {}
        for table in ("_SIGNATURES", "_TESTING_SIGNATURES"):
            node = assignments[table]
            self.assertIsInstance(node, ast.Dict)
            for key, value in zip(node.keys, node.values):
                name = ast.literal_eval(key)
                self.assertNotIn(name, bindings)
                self.assertIsInstance(value, ast.Tuple)
                self.assertIsInstance(value.elts[1], ast.List)
                bindings[name] = (ast.unparse(value.elts[0]),
                                  [ast.unparse(a) for a in value.elts[1].elts])
        declared = re.search(r"^#define\s+TALOS_NODE_ABI_VERSION\s+(\d+)u?\s*$",
                             self.raw_header, re.MULTILINE)
        self.assertIsNotNone(declared)
        self.assertEqual(int(declared.group(1)), version)
        body = self.header.split('extern "C" {', 1)[1].rsplit("}", 1)[0]
        body = re.sub(r"typedef[^;]*;", "", body)
        declarations = {}
        for match in re.finditer(
                r"([\w\s*]*?[\s*])(talos_\w+)\s*\(([^()]*)\)\s*;", body):
            result, name, parameters = match.groups()
            self.assertNotIn(name, declarations)
            parameters = parameters.strip()
            parameters = ([] if parameters in ("", "void")
                          else parameters.split(","))
            declarations[name] = (_ctypes_of(result),
                                  [_ctypes_of(_parameter_type(p))
                                   for p in parameters])
        self.assertTrue(declarations)
        self.assertEqual(declarations.keys(), bindings.keys())
        for name, (result, parameters) in declarations.items():
            with self.subTest(function=name):
                restype, argtypes = bindings[name]
                self.assertEqual(result[1], restype, "restype")
                self.assertEqual(len(parameters), len(argtypes))
                for index, ((c_type, expected), actual) in enumerate(
                        zip(parameters, argtypes)):
                    if (c_type, actual) in _ALSO_ACCEPTED:
                        continue
                    self.assertEqual(expected, actual,
                                     f"argument {index} ({c_type})")

    # REQ-CONTRACT-13: every struct the ABI passes has a ctypes mirror with
    # the header's fields, in its order, each of the ctypes type its C type
    # maps to. Sizes and offsets alone (talos_test's AbiLayoutTest) pass a
    # float read as int32_t, a sign flip, or a width change padding absorbs.
    def test_structs_match_header(self):
        header_structs = _header_structs(self.header)
        self.assertIn("TalosSample", header_structs)
        problems = _struct_mismatches(header_structs,
                                      _python_structs(self.abi_tree))
        self.assertEqual(problems, [], "\n".join(problems))

    # REQ-CONTRACT-13: the struct check fails closed on a C type it cannot
    # map and on a header field the mirror lacks, even one padding hides.
    def test_struct_check_rejects_unknown_types_and_missing_fields(self):
        with self.assertRaisesRegex(AssertionError,
                                    r"TalosX\.flag: .*'bool'"):
            _header_structs("typedef struct TalosX { bool flag; } TalosX;")
        header = _header_structs(
            "typedef struct TalosX { double a; int32_t b; int32_t c; } "
            "TalosX;")
        mirror = _python_structs(ast.parse(
            "class X(ctypes.Structure):\n"
            "    _fields_ = [('a', c_double), ('b', c_int32)]\n"))
        self.assertEqual(
            _struct_mismatches(header, mirror),
            ["TalosX: fields ['a', 'b', 'c'] in node_api.h, ['a', 'b'] in "
             "_abi.py"])

    def test_constants_match_header(self):
        constants = _header_constants(self.header)
        constants.pop("NODE_ABI_VERSION", None)  # checked as the version
        self.assertIn("MODE_VELOCITY", constants)
        assignments = self._abi_assignments()
        for name, value in constants.items():
            with self.subTest(constant=name):
                self.assertIn(name, assignments)
                self.assertEqual(_value(assignments[name]), value)

    def test_all_int_enums_come_from_abi(self):
        constants = _header_constants(self.header)
        found = {}
        for key, tree in self.module_trees.items():
            for statement in tree.body:
                if (isinstance(statement, ast.ClassDef) and
                        _is_int_enum(statement)):
                    members = {}
                    for item in statement.body:
                        if isinstance(item, ast.Assign):
                            members[item.targets[0].id] = ast.unparse(
                                item.value)
                    found[(key, statement.name)] = members
        self.assertEqual(found.keys(), _ENUM_PREFIXES.keys())
        for (key, class_name), prefix in _ENUM_PREFIXES.items():
            with self.subTest(enum=class_name):
                expected_names = {
                    name[len(prefix):]
                    for name in constants
                    if name.startswith(prefix)
                }
                self.assertTrue(expected_names, f"no TALOS_{prefix}* in header")
                self.assertEqual(
                    found[(key, class_name)],
                    {m: f"_abi.{prefix}{m}" for m in expected_names})

    # REQ-CONTRACT-15: Python reaches talOS only through talOS/node_api and
    # reimplements no wire format.
    def test_python_abi_boundary(self):
        self.assertTrue(self.talos_sources, "no talOS/python/talos/*.py files")
        expected_allowed = (_STRUCT_ALLOWED | _CDLL_ALLOWED
                            | _IMPORTLIB_UTIL_ALLOWED)
        self.assertTrue(
            expected_allowed.issubset(self.talos_sources),
            f"allowlist names missing files: "
            f"{sorted(expected_allowed - set(self.talos_sources))}")
        violations = []
        for rel_path, source in sorted(self.talos_sources.items()):
            violations.extend(_check_python_abi_boundary(rel_path, source))
        self.assertEqual(violations, [], "\n".join(violations))

    # REQ-CONTRACT-15: boundary check fails closed on forbidden imports,
    # disallowed struct/CDLL usage, and dynamic import escapes.
    def test_python_abi_boundary_rejects_violations(self):
        for mod in sorted(_FORBIDDEN_IMPORTS):
            for snippet in (
                f"import {mod}\n",
                f"import {mod}.sub as alias\n",
                f"from {mod} import thing\n",
                f"def f():\n    import {mod}\n",
            ):
                with self.subTest(module=mod, snippet=snippet.strip()):
                    self.assertTrue(
                        _check_python_abi_boundary("devices.py", snippet),
                        f"expected violation for {snippet!r}")

        dynamic_escapes = [
            ("__init__.py", "__import__('socket')\n"),
            ("devices.py", "builtins.__import__('socket')\n"),
            ("devices.py", "from builtins import __import__ as imp\n"),
            ("devices.py", "getattr(builtins, '__import__')('socket')\n"),
            ("devices.py", "import importlib\nimportlib.import_module('socket')\n"),
            ("__init__.py", "import importlib\nimportlib.import_module('socket')\n"),
            ("__init__.py", "from importlib import import_module as im\n"),
            ("__init__.py", "from importlib import *\n"),
            ("__init__.py", "getattr(importlib, 'import_module')('socket')\n"),
            ("devices.py", "import importlib.util\n"),
            ("__init__.py", "import importlib.machinery\n"),
            ("devices.py", "exec('import socket')\n"),
            ("devices.py", "eval(\"__import__('socket')\")\n"),
        ]
        for rel_path, snippet in dynamic_escapes:
            with self.subTest(escape=snippet.strip(), file=rel_path):
                self.assertTrue(
                    _check_python_abi_boundary(rel_path, snippet),
                    f"expected violation in {rel_path} for {snippet!r}")

        disallowed_struct = [
            ("devices.py", "import struct\n"),
            ("testing.py", "import struct as s\n"),
            ("_abi.py", "from struct import pack\n"),
            ("__init__.py", "from struct import Struct\n"),
            ("mechanisms.py", "from talos import _messages\n_messages.struct.pack('<d', 1.0)\n"),
            ("devices.py", "getattr(mod, 'struct')\n"),
            ("sub/_messages.py", "import struct\n"),
            ("_messages.py", "import _struct\n"),
        ]
        for rel_path, snippet in disallowed_struct:
            with self.subTest(disallowed_struct=snippet.strip(), file=rel_path):
                self.assertTrue(
                    _check_python_abi_boundary(rel_path, snippet),
                    f"expected struct violation in {rel_path} for {snippet!r}")

        for rel_path in sorted(_STRUCT_ALLOWED):
            with self.subTest(allowed_struct=rel_path):
                self.assertEqual(
                    _check_python_abi_boundary(rel_path, "import struct\n"),
                    [])

        disallowed_cdll = [
            ("devices.py", "import ctypes\nctypes.CDLL('libfoo.so')\n"),
            ("testing.py", "import ctypes as c\nc.CDLL('libfoo.so')\n"),
            ("mechanisms.py", "import ctypes\nctypes.cdll.LoadLibrary('libfoo.so')\n"),
            ("devices.py", "from ctypes import CDLL as L\nL('libfoo.so')\n"),
            ("_messages.py", "from ctypes import cdll\n"),
            ("devices.py", "from ctypes import *\n"),
            ("devices.py", "getattr(ctypes, 'CDLL')('libfoo.so')\n"),
            ("devices.py", "builtins.getattr(ctypes, 'cdll')\n"),
            ("devices.py", "import ctypes\nctypes.PyDLL('libfoo.so')\n"),
            ("devices.py", "import ctypes\nctypes.LibraryLoader(object)\n"),
            ("devices.py", "import ctypes.util\n"),
            ("sub/_abi.py", "import ctypes\nctypes.CDLL('libfoo.so')\n"),
            ("_abi.py", "import _ctypes\n"),
        ]
        for rel_path, snippet in disallowed_cdll:
            with self.subTest(disallowed_cdll=snippet.strip(), file=rel_path):
                self.assertTrue(
                    _check_python_abi_boundary(rel_path, snippet),
                    f"expected CDLL violation in {rel_path} for {snippet!r}")

        for rel_path in sorted(_CDLL_ALLOWED):
            with self.subTest(allowed_cdll=rel_path):
                self.assertEqual(
                    _check_python_abi_boundary(
                        rel_path, "import ctypes\nctypes.CDLL('libtalos.so')\n"),
                    [])
        self.assertEqual(
            _check_python_abi_boundary(
                "devices.py", "import ctypes\nctypes.c_int32(0)\n"),
            [])

    # REQ-CONTRACT-15: a module that reads a shared-memory slot or decodes a
    # wire buffer itself, with no transport import (os.open on /dev/shm,
    # os.pread, open(), array, memoryview, int.from_bytes, ctypes
    # from_buffer), is refused naming file:line and the construct; os's path
    # and environment helpers and a memoryview type check stay allowed. What
    # the lint cannot see (names built at run time) is stated at
    # _FORBIDDEN_IMPORTS.
    def test_python_abi_boundary_rejects_raw_memory_reads(self):
        reads = [
            ("import os\nfd = os.open('/dev/shm/hw.state', os.O_RDONLY)\n",
             "state_peek.py:2: os.open "),
            ("import os as o\no.pread(3, 64, 0)\n",
             "state_peek.py:2: os.pread "),
            ("from os import read\n", "state_peek.py:1: os 'read' "),
            ("import os\ngetattr(os, 'read')(3, 64)\n",
             "state_peek.py:2: getattr(os, 'read') "),
            ("data = open('/dev/shm/hw.state', 'rb').read()\n",
             "state_peek.py:1: forbidden builtin call 'open'"),
            ("view = memoryview(data)\n",
             "state_peek.py:1: forbidden builtin call 'memoryview'"),
            ("import array\n", "state_peek.py:1: forbidden import 'array'"),
            ("from pathlib import Path\n",
             "state_peek.py:1: forbidden import from 'pathlib'"),
            ("import io\n", "state_peek.py:1: forbidden import 'io'"),
            ("x = int.from_bytes(data[0:8], 'little')\n",
             "state_peek.py:1: forbidden buffer read 'from_bytes'"),
            ("import ctypes\nctypes.c_double.from_buffer_copy(data)\n",
             "state_peek.py:2: forbidden buffer read 'from_buffer_copy'"),
            ("getattr(int, 'from_bytes')(data, 'little')\n",
             "state_peek.py:1: forbidden getattr('from_bytes')"),
        ]
        for snippet, expected in reads:
            with self.subTest(snippet=snippet.strip()):
                violations = _check_python_abi_boundary("state_peek.py",
                                                        snippet)
                self.assertTrue(
                    any(v.startswith(expected) for v in violations),
                    f"{expected!r} not in {violations}")
        self.assertEqual(
            _check_python_abi_boundary(
                "_abi.py",
                "import os\nos.path.join(os.environ.get('X', ''), 'lib')\n"
                "from os import fspath\n"
                "isinstance(data, (bytes, memoryview))\n"),
            [])


if __name__ == "__main__":
    unittest.main()
