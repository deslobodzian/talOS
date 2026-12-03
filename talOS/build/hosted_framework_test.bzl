"""An analysis test of the one framework image a talos_cc_shared_node links.

A hosted library takes //talOS/node_api:libtalos_node.so as its dynamic
dependency. cc_shared_library refuses, at analysis, a library that links a
target the framework links but does not export ("linked statically by
different cc_shared_libraries but not exported", naming it); one the
framework exports links from that image, never a second time. The test
analyses a hosted fixture listing framework targets under
--allow_analysis_failures, so that refusal is reported as the test's
failure, and reads the providers both libraries return.
"""

load("@rules_cc//cc/common:cc_shared_library_info.bzl", "CcSharedLibraryInfo")

_allow_analysis_failures = analysis_test_transition(
    settings = {"//command_line_option:allow_analysis_failures": "True"},
)

def _hosted_framework_test_impl(ctx):
    problems = []
    framework = ctx.attr.framework[CcSharedLibraryInfo]
    exported = {str(label): True for label in framework.exports}
    unexported = [
        str(label)
        for label in framework.link_once_static_libs
        if str(label) not in exported
    ]
    if unexported:
        problems.append(
            "%s links but does not export %s: a hosted library listing one fails analysis" %
            (ctx.attr.framework.label, ", ".join(sorted(unexported))),
        )

    # A label attribute with a transition holds a list of one target.
    hosted = ctx.attr.hosted[0]
    if AnalysisFailureInfo in hosted:
        problems.append("%s: analysis failed; it must pass:\n%s" % (
            hosted.label,
            "\n".join([cause.message for cause in hosted[AnalysisFailureInfo].causes.to_list()]),
        ))
    else:
        static = [
            str(label)
            for label in hosted[CcSharedLibraryInfo].link_once_static_libs
            if Label(str(label)).package != hosted.label.package
        ]
        if static:
            problems.append("%s links a second copy of %s" % (hosted.label, ", ".join(sorted(static))))
    return [AnalysisTestResultInfo(success = not problems, message = "\n".join(problems))]

hosted_framework_test = rule(
    implementation = _hosted_framework_test_impl,
    analysis_test = True,
    doc = "Fails unless `framework` exports every library it links and " +
          "`hosted` analyses and links no library outside its own package.",
    attrs = {
        "framework": attr.label(providers = [CcSharedLibraryInfo]),
        "hosted": attr.label(cfg = _allow_analysis_failures),
    },
)
