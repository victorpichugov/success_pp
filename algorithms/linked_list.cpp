
#include <iostream>
#include <algorithm>
#include <forward_list>


int main() {
    size_t n;
    std::forward_list<int> test_list;
    std::cin >> n;

    auto tail = test_list.before_begin(); // до первого элемента
    for (size_t i = 0; i < n; ++i) {
        int node;
        std::cin >> node;
        tail = test_list.insert_after(tail, node);  // вставляем в конец, двигая хвост
    }
    
    int value;
    std::cin >> value;
    test_list.remove(value);

    if (test_list.empty()) {
        std::cout << "None";
    } else {
        bool first = true;
        for (int x: test_list) {
            if (!first) std::cout << " ";
            std::cout << x;
            first = false;
        }
        std::cout << "\n";
    }

    return 0;
}