"""An analysis test of the source-config check in talos_bundle, talos_sim and talos_graph_test.

It analyses each target under --allow_analysis_failures, so a target that
fails analysis is judged by its AnalysisFailureInfo instead of failing the
build. Bazel's own analysis-test hooks; no Skylib.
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
    for target in ctx.attr.accepted:
        messages = _messages(target)
        if messages != None:
            problems.append("%s: analysis failed; it must pass:\n%s" % (target.label, messages))
    return [AnalysisTestResultInfo(success = not problems, message = "\n".join(problems))]

config_source_test = rule(
    implementation = _config_source_test_impl,
    analysis_test = True,
    doc = "Fails unless each `refused` target fails analysis naming its value " +
          "and each `accepted` target passes.",
    attrs = {
        "accepted": attr.label_list(cfg = _allow_analysis_failures),
        "refused": attr.label_keyed_string_dict(cfg = _allow_analysis_failures),
    },
)
