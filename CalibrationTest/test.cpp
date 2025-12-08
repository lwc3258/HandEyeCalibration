#include <iostream>
#include <filesystem>

int main() {
    std::filesystem::path p = "test.txt";
    std::cout << p << std::endl;
    return 0;
}
