namespace talos::systemcore {
int RunSystemCoreNodeMain(int argc, char** argv);
}  // namespace talos::systemcore

int main(int argc, char** argv) {
  return talos::systemcore::RunSystemCoreNodeMain(argc, argv);
}
