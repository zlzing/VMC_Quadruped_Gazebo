#include <iostream>
#include <sdf/Root.hh>

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    sdf::Root root;
    const auto errors = root.Load(argv[1]);
    for (const auto &error : errors)
        std::cerr << error.Message() << '\n';
    return errors.empty() && root.WorldCount() == 1 ? 0 : 1;
}
