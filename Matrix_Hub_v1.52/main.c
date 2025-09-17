#include <stdio.h>
#include <stdlib.h>
#include "matrix.h"
# include "./solver_plugin/plugin_LP_Sover.h"


int main(int argc, char *argv[]) {
    system("color 0F");
    
    int row, column;

    //真实力矩阵 F_true生成
    //_mat_1是实验中的实际载荷F=（Fx,Fy,Fz,Mx,My,Mz）
    MATRIX_TYPE _mat_1[6][6] = {-1.9242, -1.7738, -8.0447, -11.4795, -0.8249, 1.0009,   //Fx
                                 8.8861, -1.9605, 6.9662, 1.0487, -19.3302, -5.4453,    //Fy
                                -7.6485, 14.1931, 8.3509, 7.2225, -4.3897, 3.0352,      //Fz
                                -14.0227, 2.9158, -2.4372, 25.8549, -17.9468, -6.0033,  //Mx
                                -14.2238, 1.9781, 2.1567, -6.6689, 8.4038, 4.8997,      //My
                                 4.8819, 15.8770, -11.6584, 1.8733, -8.8803, 7.3936};   //Mz
    row = sizeof(_mat_1) / sizeof(_mat_1[0]);
	column = sizeof(_mat_1[0]) / sizeof(_mat_1[0][0]);
    Matrix *mat_1 = Matrix_gen(row, column, _mat_1);
    
    //电信号矩阵 V_true生成
    //_mat_2是传感器的6通道电压值V
    MATRIX_TYPE _mat_2[6][6] = {-1.9965, -1.4800, -7.6501, -11.3326, -0.9099, 1.0296,   //Vx
                                9.0467, -2.1486, 6.4515, 1.4909, -19.3139, -5.2064,     //Vy
                                -7.4697, 14.3090, 7.5090, 7.0726, -4.4264, 3.1948,      //Vz
                                -13.6525, 2.3968, -2.8086, 25.9777, -18.5847, -5.5765,  //Vmx
                                -13.9965, 2.1836, 1.9906, -6.8420, 8.4432, 4.6804,      //Vmy
                                4.4772, 16.3494, -11.6230, 1.7901, -9.1663, 7.6950};    //Vmz
    row = sizeof(_mat_2) / sizeof(_mat_2[0]);
		column = sizeof(_mat_2[0]) / sizeof(_mat_2[0][0]);
    Matrix *mat_2 = Matrix_gen(row, column, _mat_2);

    //最小二乘解标定矩阵C
    Matrix *C;
    //C = (V^T * V)^(-1) * (V^T * F)
    C =  M_mul( M_Inverse( M_mul(M_T(mat_2), mat_2)), M_mul(M_T(mat_2), mat_1));
    printf("标定矩阵C：\n");
	M_print(C);
    printf("\n");
	
	
    //测试标定矩阵
    Matrix *F_est;
    
	//定义测试电压向量
    MATRIX_TYPE _mat_3[6][1] = {-1.4800, -2.1486, 14.3090, 2.3968, 2.1836, 16.3494};
    row = 6;
    column = 1;
    Matrix *V_test = Matrix_gen(row, column, _mat_3);
    F_est = M_mul(C, V_test);
    
	//输出测试结果
	printf("V_test:\n");
    M_print(M_T(V_test));
    printf("\n");
    
    printf("F_est:\n");
    M_print(M_T(F_est));
    printf("\n");
    
    printf("F_real:\n-1.7738, -1.9605, 14.1931, 2.9158, 1.9781, 15.8770\n");
}
