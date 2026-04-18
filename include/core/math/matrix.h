#ifndef CORE_MATH_MATRIX_H
#define CORE_MATH_MATRIX_H
#include <iostream>
#include <cstring>
#include <stdexcept>

namespace core{
namespace math{



class Matrix{
private:
  int rows_ ;
  int cols_ ;
  double * data_;

public:
int rows() const {return rows_;}
int cols() const {return cols_;}
Matrix(int rows, int cols){
  rows_ = rows;
  cols_ = cols;
  data_ = new double [rows_*cols_];
  std::memset(data_, 0, rows_*cols_*sizeof(double)); 
}


~Matrix(){delete[] data_;}


};
}//namespcae math
}// namespace core


#endif //CORE_MATH_MATRIX_H
