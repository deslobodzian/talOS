"""An analysis test of the source-config check in talos_bundle, talos_sim and talos_graph_test.

It analyses each target under --allow_analysis_failures, so a target that
fails analysis is judged by its AnalysisFailureInfo instead of failing the
build. Bazel's own analysis-test hooks; no Skylib. config_source_tree makes
the generated directories its fixtures put in a sim's or graph test's runfiles.
"""

_allow_analysis_failures = analysis_test_transition(
    settings = {"//command_line_option:allow_analysis_failures": "True"},
)

def _messages(target):
    if AnalysisFailureInfo not in target:
        return None
    return "\n".join([cause.message for cause in target[AnalysisFailureInfo].causes.to_list()])

def _config_source_test_impl(ctx):
    problems = []
    for target, offender in ctx.attr.refused.items():
        messages = _messages(target)
        if messages == None:
            problems.append("%s: analysis passed; it must fail naming %s" % (target.label, offender))
            continue
        for needle in [offender, "is not a source file", "check_commissioning"]:
            if needle not in messages:
                problems.append("%s: its analysis error does not say %r:\n%s" % (target.label, needle, messages))
    for target, expected in ctx.attr.directories_checked.items():
        # The check's arguments pair each directory's path with the targets
        # that brought it.
        checked = []
        for action in [a for a in target.actions if a.mnemonic == "TalosConfigDirectoryCheck"]:
            short_paths = {f.path: f.short_path for f in action.inputs.to_list()}
            checked += [
                "%s, brought by %s" % (short_paths[arg], action.argv[i + 1])
                for i, arg in enumerate(action.argv[:-1])
                if arg in short_paths
            ]
        if expected not in checked:
            problems.append("%s: no TalosConfigDirectoryCheck action reads %s; it reads %s" % (target.label, expected, checked))
    for target in ctx.attr.accepted:
        messages = _messages(target)
        if messages != None:
            problems.append("%s: analysis failed; it must pass:\n%s" % (target.label, messages))
    return [AnalysisTestResultInfo(success = not problems, message = "\n".join(problems))]

config_source_test = rule(
    implementation = _config_source_test_impl,
    analysis_test = True,
    doc = "Fails unless each `refused` target fails analysis naming its value, " +
          "each `directories_checked` target (a talos_sim's or talos_graph_test's " +
          "<name>_config_sources) registers the action that looks into the " +
          "generated directory its value names (`<short path>, brought by <labels>`, " +
          "the targets the action names as carrying it), and each `accepted` target passes.",
    attrs = {
        "accepted": attr.label_list(cfg = _allow_analysis_failures),
        "directories_checked": attr.label_keyed_string_dict(cfg = _allow_analysis_failures),
        "refused": attr.label_keyed_string_dict(cfg = _allow_analysis_failures),
    },
)

def _config_source_tree_impl(ctx):
    tree = ctx.actions.declare_directory(ctx.label.name)
    ctx.actions.run_shell(
        outputs = [tree],
        command = 'tree="$1"; shift; for f in "$@"; do mkdir -p "$tree/$(dirname "$f")" && : > "$tree/$f"; done',
        arguments = [tree.path] + ctx.attr.files,
        mnemonic = "ConfigSourceTree",
    )
    return [DefaultInfo(files = depset([tree]), runfiles = ctx.runfiles(files = [tree]))]

config_source_tree = rule(
    implementation = _config_source_tree_impl,
    doc = "A generated directory (tree artifact) of empty files at the paths `files` gives.",
    attrs = {"files": attr.string_list(mandatory = True)},
)
