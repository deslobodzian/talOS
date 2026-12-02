"""A test that a shared library's own link refuses a symbol nothing defines.

A link failure happens when an action runs, after analysis, so
--allow_analysis_failures (hosted_framework_test, config_source_test)
cannot judge it, and a failing link of the library itself would fail the
build rather than the test. The test instead reruns the library's own
CppLink action: its command line, inputs and environment, read from the
target's actions, with only the output moved into the test's directory, so
the flags judged are the ones the rule gives the link, not a copy. The rerun
records its exit status and the linker's messages, and the test passes only
when the link failed naming `symbol`. The library itself is never linked.
"""

def _link_refusal_test_impl(ctx):
    links = [a for a in ctx.attr.library.actions if a.mnemonic == "CppLink"]
    if len(links) != 1:
        fail("%s registers %d CppLink actions; expected one" % (ctx.attr.library.label, len(links)))
    link = links[0]
    argv = list(link.argv)
    if [arg for arg in argv if arg.startswith("@")]:
        fail("%s links through a params file, which this test cannot rerun" % ctx.attr.library.label)
    outputs = [f.path for f in link.outputs.to_list()]
    out_at = [i + 1 for i, arg in enumerate(argv[:-1]) if arg == "-o" and argv[i + 1] in outputs]
    if len(out_at) != 1:
        fail("%s's link names no single -o output among %s" % (ctx.attr.library.label, outputs))

    relinked = ctx.actions.declare_directory(ctx.label.name + "_relink")
    status = ctx.actions.declare_file(ctx.label.name + ".status")
    messages = ctx.actions.declare_file(ctx.label.name + ".linker_messages")
    argv[out_at[0]] = relinked.path + "/" + argv[out_at[0]].rpartition("/")[2]
    ctx.actions.run_shell(
        inputs = link.inputs,
        outputs = [relinked, status, messages],
        env = link.env,
        # The rerun's outcome is the test's to judge: this action succeeds
        # whatever the link does.
        command = 'status="$1"; messages="$2"; shift 2; "$@" > "$messages" 2>&1; echo $? > "$status"',
        arguments = [status.path, messages.path] + argv,
        mnemonic = "TalosLinkRefusal",
        progress_message = "Relinking %s to see it refused" % ctx.attr.library.label,
    )

    script = ctx.actions.declare_file(ctx.label.name + ".sh")
    ctx.actions.write(
        output = script,
        is_executable = True,
        content = """#!/bin/sh
status=$(cat '{status}')
if [ "$status" = 0 ]; then
  echo "{library}: linked with {symbol} undefined; its link must refuse it"
  exit 1
fi
if ! grep -q -- '{symbol}' '{messages}'; then
  echo "{library}: the link failed (status $status) without naming {symbol}:"
  cat '{messages}'
  exit 1
fi
""".format(
            library = ctx.attr.library.label,
            messages = messages.short_path,
            status = status.short_path,
            symbol = ctx.attr.symbol,
        ),
    )
    return [DefaultInfo(
        executable = script,
        runfiles = ctx.runfiles(files = [status, messages]),
    )]

link_refusal_test = rule(
    implementation = _link_refusal_test_impl,
    test = True,
    doc = "Fails unless rerunning `library`'s own link fails, naming `symbol`.",
    attrs = {
        "library": attr.label(mandatory = True),
        "symbol": attr.string(mandatory = True),
    },
)
