#include <iostream>
#include <Eigen/Dense>

int main()
{
    Eigen::Matrix3d R_in;
    R_in << 0.904137, -0.009658, -0.428225,
            0.001336,  1.001188,  0.004782,
            0.424351, -0.003348,  0.903545;

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(
        R_in, Eigen::ComputeFullU | Eigen::ComputeFullV);

    Eigen::Matrix3d R_align = svd.matrixU() * svd.matrixV().transpose();

    if (R_align.determinant() < 0.0)
    {
        Eigen::Matrix3d U = svd.matrixU();
        U.col(2) *= -1.0;
        R_align = U * svd.matrixV().transpose();
    }

    std::cout << "R_in =\n" << R_in << "\n\n";
    std::cout << "R_align =\n" << R_align << "\n\n";
    std::cout << "det(R_align) = " << R_align.determinant() << "\n\n";
    std::cout << "R_align^T * R_align =\n" << R_align.transpose() * R_align << "\n";

    return 0;
}