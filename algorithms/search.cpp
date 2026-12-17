
#include <iostream>
#include <vector>
#include <algorithm>
#include <string>
#include <iomanip>

int linear_search(std::vector<int> &data, int target) {
    auto it = std::find(data.begin(), data.end(), target); // это итератор, а не индекс
    return it != data.end() ? it - data.begin() : -1;
}

void find_min_max(std::vector<int> &data) {
    int min = data[0];
    int max = data[0];

    for (size_t i = 0; i < data.size(); ++i) {
        if (max < data[i]) max = data[i];
        if (min > data[i]) min = data[i];
    }
    std::cout << min << std::endl;
    std::cout << max;
}

void find_most_frequent_element(std::vector<int> &data) {
    int max_count = 1;
    int max_count_el = data[0];

    for (size_t i = 0; i < data.size(); ++i)
    {
        int current_count = std::count(data.begin(), data.end(), data[i]);
        if (current_count > max_count) {
            max_count = current_count;
            max_count_el = data[i];
        }
    }

    if (max_count >= 2) {
        std::cout << max_count_el; 
    } else {
        std::cout << "NO"; 
    }
}

size_t local_min(std::vector<int> &data) {
    size_t count = 0;
    for (size_t i = 1; i < data.size() - 1; ++i)
    {
        if ((data[i - 1] > data[i]) && (data[i] < data[i + 1])) {
            count++;
        }
    }
    
    return count;
}

void binary_search(std::vector<int> &data, int target) {
    size_t n = data.size();
    int left = 0;
    int right = n - 1;
    while (left <= right) {
        int mid = (right - left) / 2 + left;
        std::cout << "mid = " << mid << std::endl;
        if (data[mid] > target) {
            right = mid - 1;
        } else if (data[mid] < target)
        {
            left = mid + 1;
        } else {
            std::cout << mid;
            break;
        }
    }
}

int left_binary_search(std::vector<int> &data, int target) {
    size_t n = data.size();
    int left = 0;
    int right = n - 1;
    int result = 0;
    while (left <= right) {
        int mid = (right - left) / 2 + left;
        if (data[mid] > target) {
            right = mid - 1;
        } else if (data[mid] < target)
        {
            left = mid + 1;
        } else {
            result = mid;
            right = mid - 1;
        }
    }
    return result;
}

int right_binary_search(std::vector<int> &data, int target) {
    size_t n = data.size();
    int left = 0;
    int right = n - 1;
    int result = 0;
    while (left <= right) {
        int mid = (right - left) / 2 + left;
        if (data[mid] > target) {
            right = mid - 1;
        } else if (data[mid] < target)
        {
            left = mid + 1;
        } else {
            result = mid;
            left = mid + 1;
        }
    }
    return result;
}

int right_binary_search_1(std::vector<int> &data, int target) {
    size_t n = data.size();
    int left = 0;
    int right = n - 1;
    int result = 0;
    while (left <= right) {
        int mid = (right - left) / 2 + left;
        if (data[mid] > target) {
            right = mid - 1;
        } else if (data[mid] < target)
        {
            result = mid; // заглушка, если нет элемента в списке
            left = mid + 1;
        } else {
            result = mid;
            left = mid + 1;
        }
    }
    return result + 1;
} 

std::string binary_search(std::vector<std::string> &data, std::string target) {
    size_t n = data.size();
    int left = 0;
    int right = n - 1;
    std::string result = "NO";
    while (left <= right) {
        int mid = (right - left) / 2 + left;
        if (data[mid] > target) {
            right = mid - 1;
        } else if (data[mid] < target)
        {
            left = mid + 1;
        } else {
            return "YES";
        }
    }
    return result;
}

double sqrt_binary(size_t n) {
    double low = 0, high = n;
    while (high - low >= 1e-4) {
        double mid = (high - low) / 2 + low;
        if (mid * mid < n) {
            low = mid;
        } else if (mid * mid > n)
        {
            high = mid;
        }
    }

    return low;
}



int main() {
    size_t n;
    std::cin >> n;
    std::cout << std::fixed << std::setprecision(3) << sqrt_binary(n);
    return 0;
}