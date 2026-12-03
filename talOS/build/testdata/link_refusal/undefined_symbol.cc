// Calls a function nothing defines, so a link that refuses undefined
// symbols fails naming it.
int talos_link_refusal_undefined();

int talos_link_refusal_uses() { return talos_link_refusal_undefined(); }
