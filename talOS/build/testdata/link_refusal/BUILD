load("//talOS/build:contract.bzl", "talos_cc_shared_node")

# link_refusal_test's fixture (//talOS/build); manual, since its link must
# fail: the test reruns that link instead of building the library.
package(default_visibility = ["//talOS/build:__pkg__"])

# A hosted library calling a function that neither it nor libtalos_node.so
# defines.
talos_cc_shared_node(
    name = "libundefined.so",
    testonly = True,
    srcs = ["undefined_symbol.cc"],
    tags = ["manual"],
)
