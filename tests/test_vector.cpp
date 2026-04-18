#include "core/math/vector.h"
#include <iostream>

int main() {

  core::math::Vector v(3);
  v.print();
  std::cout << "v.size() = " << v.size() << std::endl;
  std::cout << "init vector v[0]: " << v[0] << std::endl;
  v[0] = 0.0;
  v[1] = 4.0;
  v[2] = 3.0;
  std::cout << "v[0] = " << v[0] << std::endl;
  double n = v.squaredNorm();
  std::cout << "v squarednorm = " << n << std::endl;
  v.normalize();
  std::cout << "v[2] = " << v[2] << std::endl;
  core::math::Vector s(3);
  s[0] = 0.0;
  s[1] = 4.0;
  s[2] = 3.0;
  s.normalize();

  double dot = s.dot(v);
  std::cout << "s*v = " << dot << std::endl;
  


  try{
    core::math::Vector v(3);
    v[3] = 1.0;
  }catch(const std::exception& e){
    std::cout<<"PASS: "<<e.what()<<std::endl;
  }

  return 0;
}
