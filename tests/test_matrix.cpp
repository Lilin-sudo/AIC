#include <iostream>
#include <cmath>
#include "core/math/matrix.h"

int main(){
    core::math::Matrix A(2,3);
    std::cout<<"A rows: "<<A.rows()<<std::endl;
    std::cout<<"A cols: "<<A.cols()<<std::endl;
    return 0;
}
