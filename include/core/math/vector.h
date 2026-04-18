#ifndef CORE_MATH_VECTOR_H
#define CORE_MATH_VECTOR_H

#include <cmath>
#include <cstring>
#include <initializer_list>
#include <iostream>
#include <algorithm>
#include <stdexcept>

namespace core {
namespace math {

class Vector {
private:
  int size_;
  double *data_;

public:
  explicit Vector(int size) {
    if (size <= 0)
      throw std::invalid_argument("Vector size must be positive!!!");
    size_ = size;
    data_ = new double[size_];
    std::memset(data_, 0, size_ * sizeof(double));
  }

  explicit Vector(std::initializer_list<double> list) {
    size_ = static_cast<int>(list.size());
    if (size_ <= 0)
      throw std::invalid_argument("Vector size must be positive!!!");
    data_ = new double[size_];
    int i = 0;
    for (double val : list) {
      data_[i++] = val;
    }
  }

  // 拷贝构造函数（Rule of Three）
  Vector(const Vector& other) : size_(other.size_), data_(new double[other.size_]) {
    std::memcpy(data_, other.data_, size_ * sizeof(double));
  }

  // 赋值运算符（Rule of Three）
  Vector& operator=(const Vector& other) {
    if (this != &other) {
      Vector tmp(other);
      std::swap(size_, tmp.size_);
      std::swap(data_, tmp.data_);
    }
    return *this;
  }

  ~Vector() { delete[] data_; }

  int size() const { return size_; }

  double &operator[](int i) {
    if (i < 0 || i >= size_) {
      throw std::invalid_argument("index out of range!!!");
    }
    return data_[i];
  }

  double operator[](int i) const {
    if (i < 0 || i >= size_) {
      throw std::invalid_argument("index out of range!!!");
    }
    return data_[i];
  }

  // 返回平方范数（不开根号）
  double squaredNorm() const {
    double sum = 0.0;
    for (int i = 0; i < size_; ++i) {
      sum += data_[i] * data_[i];
    }
    return sum;
  }

  // 返回范数（开根号）
  double norm() const {
    return std::sqrt(squaredNorm());
  }

  void normalize() {
    double sqn = squaredNorm();
    if (sqn == 0.0) {
      throw std::runtime_error("Cannot normalize zero Vector");
    }
    double inv_n = 1.0 / std::sqrt(sqn);
    for (int i = 0; i < size_; ++i) {
      data_[i] *= inv_n;
    }
  }

  void print() const {
    std::cout << "[";
    for (int i = 0; i < size_; ++i) {
      std::cout << data_[i];
      if (i < size_ - 1) {
        std::cout << ", ";
      }
    }
    std::cout << "]\n";
  }

  double dot(const Vector &other) const {
    if (size_ != other.size_) {
      throw std::runtime_error("Vector size does not match!");
    }
    double dot_product = 0.0;
    for (int i = 0; i < size_; ++i) {
      dot_product += data_[i] * other.data_[i];
    }
    return dot_product;
  }

  static Vector Zero(int size) {
    return Vector(size);
  }
};

inline Vector operator+(const Vector& lhs, const Vector& rhs) {
  if (lhs.size() != rhs.size()) {
    throw std::invalid_argument("Vector size does not match!!!");
  }
  Vector result(lhs.size());
  for (int i = 0; i < lhs.size(); ++i) {
    result[i] = lhs[i] + rhs[i];
  }
  return result;
}

inline Vector operator-(const Vector& v) {
  Vector result(v.size());
  for (int i = 0; i < v.size(); ++i) {
    result[i] = -v[i];
  }
  return result;
}

inline Vector operator-(const Vector& lhs, const Vector& rhs) {
  if (lhs.size() != rhs.size()) {
    throw std::invalid_argument("Vector size does not match!!!");
  }
  Vector result(lhs.size());
  for (int i = 0; i < lhs.size(); ++i) {
    result[i] = lhs[i] - rhs[i];
  }
  return result;
}

inline Vector operator*(const Vector& v, double scalar) {
  Vector result(v.size());
  for (int i = 0; i < v.size(); ++i) {
    result[i] = v[i] * scalar;
  }
  return result;
}

inline Vector operator*(double scalar, const Vector& v) {
  return v * scalar;
}

} // namespace math
} // namespace core

#endif // CORE_MATH_VECTOR_H
