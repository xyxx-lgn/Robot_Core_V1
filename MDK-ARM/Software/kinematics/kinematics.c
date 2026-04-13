#include "Kinematics.h"




//DH参数数据
//SW模型里面的theta2初始值为-PI/2，其余为0
static float d_value[6] = {0,0,0,131.59f,0,0};
static float a_value[6] = {0,0,160.0f,82.5f,0,0};
static float alpha_value[6] = {0,PI_2,0,PI_2,-PI_2,PI_2};
float theta_value_Init[6] = {0,PI_2,0,0,0,0};
float theta_value[6] = {0,0,0,0,0,0};


/*
函数功能:
	用于n*n阶矩阵乘法
输入：
	float* firstMatrix    ，第一个矩阵，传入二维数组的首行地址，如T[4][4]数组，则传入T[0]
	float* secondMatrix   ，第二个矩阵，传参同上
	float* result         ，结果矩阵，传参同上
	int n                  ，传入矩阵的阶数，n是阶数
*/
static void multiplyMatrices(float* firstMatrix,float* secondMatrix,float* result,int n)
{
	for(int i=0;i<n;i++)
	{
		for(int j=0;j<n;j++)
		{
			*(result+i*n+j)=0;      //初始化当前结果矩阵元素为0
			for(int k=0;k<n;k++)
			{
				*(result+i*n+j) += *(firstMatrix+i*n+k) * *(secondMatrix+k*n+j); 
			}
		}
	}
}


/*
函数功能：
	求解出每个相邻的变换矩阵如T(0到1),通过求解得到每个相邻的变换矩阵
输入：
	float theta     当前其次变换矩阵的theta值,为弧度值
	float T[4][4]   储存求得的其次变换矩阵
	int num          当前变换矩阵的标号，便于调用DH参数里面的值进行计算
*/

static void forward_singleT_transform(float theta,float T[4][4],int num)
{
	T[0][0] = cos(theta);
	T[0][1] = -sin(theta);
	T[0][2] = 0;
	T[0][3] = a_value[num];  //
	
	T[1][0] = sin(theta)*cos(alpha_value[num]);
	T[1][1] = cos(theta)*cos(alpha_value[num]);
	T[1][2] = -sin(alpha_value[num]);
	T[1][3] = -sin(alpha_value[num])*d_value[num];  //
	
	T[2][0] = sin(theta)*sin(alpha_value[num]);
	T[2][1] = cos(theta)*sin(alpha_value[num]);
	T[2][2] = cos(alpha_value[num]);
	T[2][3] = cos(alpha_value[num])*d_value[num];  //
	
	T[3][0] = 0;
	T[3][1] = 0;
	T[3][2] = 0;
	T[3][3] = 1;  
}


/*
函数功能：
	正运动学求解位姿
	由输入theta值来求解最终的变换矩阵，在六轴里面就是输入6个电机角度求解最终的变换矩阵T，
	即坐标系0和6间的变换矩阵

输入：
	float* theta       ，用于传入含有6电机角度值的数组，为弧度值角度
	float pose[3][3]   ，用于储存最终变换矩阵的姿态部分
	float* position    ，用于储存最终变换矩阵的坐标部分[x,y,z]'
*/

void forward_calculate_pose_position(float* theta,float pose[3][3],float* position)
{
	float T0[4][4];
	float T1[4][4];
	float T2[4][4];
	//先拿到第一个矩阵，便于后面相乘
	forward_singleT_transform(theta[0],T0,0);
	
	for(int i=1;i<6;i++)
	{
		forward_singleT_transform(theta[i],T1,i);    //求得下一个变换矩阵 
		multiplyMatrices(T0[0],T1[0],T2[0],4);       //矩阵相乘
		for(int j=0;j<4;j++)
		{
			for(int k=0;k<4;k++)
			{
				T0[j][k] = T2[j][k];  //将数据复制回要相乘的矩阵，继续相乘得到最终矩阵
			}
		}
	}
	
	//拿出最终变换矩阵的姿态部分
	for(int i=0;i<3;i++)
	{
		for(int j=0;j<3;j++)
		{
			pose[i][j] = T0[i][j];
		}
	}
	
	//拿出最终变换矩阵的位置部分
	for(int k=0;k<3;k++)
	{
		position[k] = T0[k][3];
	}
	
}


/*
函数功能：求解方程的解(求x，y即sin(theta)和cos(theta)，其中m，n，e已知,不为0，取消代码中的检查部分)
			mx+ny=e
			x*x+y*y=1
*/	
static void solve_line_circle_eq(float m,float n,float e,float sin_cos_theta[2][2])
{
	//临时变量，减少运算
	float temp = m*m+n*n;         
    float temp_D = temp - e*e;
	if(temp_D<0)	 //出现意外退出程序
	{
		for(int i=0;i<2;i++)
		{
			for(int j=0;j<2;j++)
			{
				sin_cos_theta[i][j] = 0;
			}
		}
		return;
	}                 
	temp_D = sqrt(temp_D);    //temp - e*e>0
	//x1，y1 = sinx,cosx
	sin_cos_theta[0][0] = (e*m+n*temp_D)/temp;
	sin_cos_theta[0][1] = (e-m*sin_cos_theta[0][0])/n;
	//x2，y2 = sinx,cosx
	sin_cos_theta[1][0] = (e*m-n*temp_D)/temp;
	sin_cos_theta[1][1] = (e-m*sin_cos_theta[1][0])/n;
}

//DH参数里面的a1和d2要求为0
static void calculate_theta3(float r,float* theta3)
{
	float m,n,e;
	m = 2*a_value[2]*d_value[3]*sin(alpha_value[3]);
	n = 2*a_value[2]*a_value[3];
	e = r-(a_value[3]*a_value[3] + d_value[3]*d_value[3] + d_value[2]*d_value[2] + a_value[2]*a_value[2] + 2*d_value[3]*d_value[2]*cos(alpha_value[3]));
	
	float sin_cos_theta3[2][2];
	solve_line_circle_eq(m,n,e,sin_cos_theta3);
	//求出两组theta3
	theta3[0] = atan2(sin_cos_theta3[0][0],sin_cos_theta3[0][1]);
	theta3[1] = atan2(sin_cos_theta3[1][0],sin_cos_theta3[1][1]);
}

//利用g3来求解theta2，而且要求cos(alpha1)=0,计算中就没有f3
static void calculate_theta2(float g3,float* f123,float* theta2)
{
	float m,n,e;
	m = sin(alpha_value[1])*f123[0];
	n = sin(alpha_value[1])*f123[1];
	e = g3;   		//又d2也等于0，因此计算进一步简化
	
	float sin_cos_theta2[2][2];
	solve_line_circle_eq(m,n,e,sin_cos_theta2);
	theta2[0] = atan2(sin_cos_theta2[0][0],sin_cos_theta2[0][1]);
	theta2[1] = atan2(sin_cos_theta2[1][0],sin_cos_theta2[1][1]);
}

//DH参数里面的a1和d2要求为0,并且由于alpha1=-PI/2，因此g2计算简化了
static void calculate_theta1(float* p,float* f123,float theta2,float* theta1)
{
	float g1 = cos(theta2)*f123[0] - sin(theta2)*f123[1];
	float g2 = -sin(alpha_value[1])*f123[2];
	float temp = g1*g1+g2*g2;
	float sin_theta1 = (g1*p[1]-g2*p[0])/temp;   //由4-46式子
	float cos_theta1 = (g1*p[0]+g2*p[1])/temp; 
	
	*theta1 = atan2(sin_theta1,cos_theta1);
}

//求解theta456
//(注意此处一个重点，我开始时的dh参数jiont23轴的Z轴正方向都朝右时，alpha0-3都为负值，但是机器人学导论里面的求解theta456的
//方法里面，默认alpha0-3大于0，不然里面的sin函数会出现正负不同值，但是cos却不影响，最终导致最终运动位置的姿态不对，位置不影响)
static void calculate_theta456(float theta1,float theta2,float theta3,float R06[3][3],int* num,float theta456[2][3])
{
	float R01[3][3],R12[3][3],R23[3][3],R34[3][3]; //在theta4=0情况下
	float R01_T[3][3],R12_T[3][3],R23_T[3][3],R34_T[3][3]; //在theta4=0情况下的转置矩阵
	float temp0[3][3],temp1[3][3],temp2[3][3],R46[3][3];
	
	R01[0][0] = cos(theta1);
	R01[0][1] = -sin(theta1);
	R01[0][2] = 0;
	R01[1][0] = sin(theta1)*cos(alpha_value[0]);
	R01[1][1] = cos(theta1)*cos(alpha_value[0]);
	R01[1][2] = -sin(alpha_value[0]);
	R01[2][0] = sin(theta1)*sin(alpha_value[0]);
	R01[2][1] = cos(theta1)*sin(alpha_value[0]);
	R01[2][2] = cos(alpha_value[0]);
	
	R12[0][0] = cos(theta2);
	R12[0][1] = -sin(theta2);
	R12[0][2] = 0;
	R12[1][0] = sin(theta2)*cos(alpha_value[1]);
	R12[1][1] = cos(theta2)*cos(alpha_value[1]);
	R12[1][2] = -sin(alpha_value[1]);
	R12[2][0] = sin(theta2)*sin(alpha_value[1]);
	R12[2][1] = cos(theta2)*sin(alpha_value[1]);
	R12[2][2] = cos(alpha_value[1]);
	
	R23[0][0] = cos(theta3);
	R23[0][1] = -sin(theta3);
	R23[0][2] = 0;
	R23[1][0] = sin(theta3)*cos(alpha_value[2]);
	R23[1][1] = cos(theta3)*cos(alpha_value[2]);
	R23[1][2] = -sin(alpha_value[2]);
	R23[2][0] = sin(theta3)*sin(alpha_value[2]);
	R23[2][1] = cos(theta3)*sin(alpha_value[2]);
	R23[2][2] = cos(alpha_value[2]);
	
	//R34,当theta4=0
	R34[0][0] = 1;
	R34[0][1] = 0;
	R34[0][2] = 0;
	R34[1][0] = 0;
	R34[1][1] = cos(alpha_value[3]);
	R34[1][2] = -sin(alpha_value[3]);
	R34[2][0] = 0;
	R34[2][1] = sin(alpha_value[3]);
	R34[2][2] = cos(alpha_value[3]);
	
	//将矩阵转置
	for(int i=0;i<3;i++)
	{
		for(int j=0;j<3;j++)
		{
			R01_T[i][j] = R01[j][i];
			R12_T[i][j] = R12[j][i];
			R23_T[i][j] = R23[j][i];
			R34_T[i][j] = R34[j][i];
		}
	}
	
	//求出R46，当theta4=0时
	//R16 = R01' * R06
	multiplyMatrices(R01_T[0],R06[0],temp0[0],3);
	//R26 = R12' * R06
	multiplyMatrices(R12_T[0],temp0[0],temp1[0],3);
	//R36 = R23' * R06
	multiplyMatrices(R23_T[0],temp1[0],temp2[0],3);
	//R46 = R34' * R06
	multiplyMatrices(R34_T[0],temp2[0],R46[0],3);
	
	/*
	求解theta456的三种情况，通过R46[2][2]来判断，因为R46[2][2] = cos(theta5)
	*/
	if(fabs(R46[2][2]-1)< 1e-8)          //1、theta5=0°
	{
		theta456[0][0] = 0;
		theta456[0][1] = 0;
		theta456[0][2] = atan2(-R46[0][1],R46[0][0]);
		*num = 1;    //只有一组解
	}
	else if(fabs(R46[2][2]-(-1))< 1e-8)  //2、theta5=180°
	{
		theta456[0][0] = 0;
		theta456[0][1] = PI;
		theta456[0][2] = atan2(R46[0][1],-R46[0][0]);  //atan2函数返回-PI~PI的值
		*num = 1;    //只有一组解
	}
	else                                 //3、theta不为0或者180时
	{
		theta456[0][1] = atan2(sqrt(R46[2][0]*R46[2][0] + R46[2][1]*R46[2][1]),R46[2][2]);
		theta456[0][0] = atan2(R46[1][2]/sin(theta456[0][1]),R46[0][2]/sin(theta456[0][1]));
		theta456[0][2] = atan2(R46[2][1]/sin(theta456[0][1]),-R46[2][0]/sin(theta456[0][1]));
	
		theta456[1][1] = atan2(-sqrt(R46[2][0]*R46[2][0] + R46[2][1]*R46[2][1]),R46[2][2]);
		theta456[1][0] = atan2(R46[1][2]/sin(theta456[1][1]),R46[0][2]/sin(theta456[1][1]));
		theta456[1][2] = atan2(R46[2][1]/sin(theta456[1][1]),-R46[2][0]/sin(theta456[1][1]));
		
		*num = 2;    //存在两组解
	}
}

int inv_calculate_theta123456(float* P,float R06[3][3],int* num,float theta123456[8][6])
{
	float r = P[0]*P[0] + P[1]*P[1] + P[2]*P[2];     //r=x*x+y*y+z*z
	float theta3[2];
	float theta2_1[2],theta2_2[2],f123_1[3],f123_2[3];
	float theta1[4];
	float theta456[2][3];
	int num0;
	
	calculate_theta3(r,theta3);   //求解出两组theta3;
	
	//求解第一组theta3的f1
	f123_1[0] = a_value[3]*cos(theta3[0])+d_value[3]*sin(alpha_value[3])*sin(theta3[0])+a_value[2];
	//求解第一组theta3的f2
	f123_1[1] = a_value[3]*cos(alpha_value[2])*sin(theta3[0])-d_value[3]*sin(alpha_value[3])*cos(alpha_value[2])*cos(theta3[0])
				-d_value[3]*sin(alpha_value[2])*cos(alpha_value[3])-d_value[2]*sin(alpha_value[2]);
	//求解第一组theta3的f3
	f123_1[2] = a_value[3]*sin(alpha_value[2])*sin(theta3[0])-d_value[3]*sin(alpha_value[3])*sin(alpha_value[2])*cos(theta3[0])
				+d_value[3]*cos(alpha_value[2])*cos(alpha_value[3])+d_value[2]*cos(alpha_value[2]);
	
	//求解第二组theta3的f1
	f123_2[0] = a_value[3]*cos(theta3[1])+d_value[3]*sin(alpha_value[3])*sin(theta3[1])+a_value[2];
	//求解第二组theta3的f2
	f123_2[1] = a_value[3]*cos(alpha_value[2])*sin(theta3[1])-d_value[3]*sin(alpha_value[3])*cos(alpha_value[2])*cos(theta3[1])
				-d_value[3]*sin(alpha_value[2])*cos(alpha_value[3])-d_value[2]*sin(alpha_value[2]);
	//求解第二组theta3的f3
	f123_2[2] = a_value[3]*sin(alpha_value[2])*sin(theta3[1])-d_value[3]*sin(alpha_value[3])*sin(alpha_value[2])*cos(theta3[1])
				+d_value[3]*cos(alpha_value[2])*cos(alpha_value[3])+d_value[2]*cos(alpha_value[2]);
	
    //由两组的theta3求解出两组f123，再由两组f123求出4组theta2
	calculate_theta2(P[2],f123_1,theta2_1);       //由第一组f123求出两个theta2
	calculate_theta2(P[2],f123_2,theta2_2);		  //由第二组f123求出两个theta2
	
	//由前面四组theta2求解出四组theta1
	calculate_theta1(P,f123_1,theta2_1[0],&theta1[0]);//theta3[0],theta2_1[0],theta1[0]
	calculate_theta1(P,f123_1,theta2_1[1],&theta1[1]);//theta3[0],theta2_1[1],theta1[1]
	calculate_theta1(P,f123_2,theta2_2[0],&theta1[2]);//theta3[1],theta2_2[0],theta1[2]
	calculate_theta1(P,f123_2,theta2_2[1],&theta1[3]);//theta3[1],theta2_2[1],theta1[3]
	
	//求出theta456的解
	calculate_theta456(theta1[0],theta2_1[0],theta3[0],R06,&num0,theta456);
	//求解总共解的个数
    for (int i = 0; i < num0; i++)
    {
        theta123456[i+ *num][0] = theta1[0];
        theta123456[i+ *num][1] = theta2_1[0];
        theta123456[i+ *num][2] = theta3[0];
        theta123456[i+ *num][3] = theta456[i][0];
        theta123456[i+ *num][4] = theta456[i][1];
        theta123456[i+ *num][5] = theta456[i][2];
    }
    *num = *num + num0;
	
    calculate_theta456(theta1[1],theta2_1[1],theta3[0],R06,&num0,theta456);
    for (int i = 0; i < num0; i++)
    {
        theta123456[i+ *num][0] = theta1[1];
        theta123456[i+ *num][1] = theta2_1[1];
        theta123456[i+ *num][2] = theta3[0];
        theta123456[i+ *num][3] = theta456[i][0];
        theta123456[i+ *num][4] = theta456[i][1];
        theta123456[i+ *num][5] = theta456[i][2];
    }
    *num = *num + num0;
	
    calculate_theta456(theta1[2],theta2_2[0],theta3[1],R06,&num0,theta456);
    for (int i = 0; i < num0; i++)
    {
        theta123456[i+ *num][0] = theta1[2];
        theta123456[i+ *num][1] = theta2_2[0];
        theta123456[i+ *num][2] = theta3[1];
        theta123456[i+ *num][3] = theta456[i][0];
        theta123456[i+ *num][4] = theta456[i][1];
        theta123456[i+ *num][5] = theta456[i][2];
    }
    *num = *num + num0;
	

    calculate_theta456(theta1[3],theta2_2[1],theta3[1],R06,&num0,theta456);
    for (int i = 0; i < num0; i++)
    {
        theta123456[i+ *num][0] = theta1[3];
        theta123456[i+ *num][1] = theta2_2[1];
        theta123456[i+ *num][2] = theta3[1];
        theta123456[i+ *num][3] = theta456[i][0];
        theta123456[i+ *num][4] = theta456[i][1];
        theta123456[i+ *num][5] = theta456[i][2];
    }
    *num = *num + num0;
	
    return 0;
}


void XYZ_Rotate_Matrices(uint8_t type,float angle,float in_pose[3][3],float out_pose[3][3])
{
	//角度转弧度
	angle = angle*0.01745329f;  //将角度转换为弧度;
	

		if(type==1)//绕X轴旋转
		{
			float x_rotate_Matrice[3][3] = { {1, 0, 0}, {0, cos(angle), -sin(angle)}, {0, sin(angle), cos(angle)} };
			multiplyMatrices(x_rotate_Matrice[0],in_pose[0],out_pose[0],3);  //旋转得左乘
		}
		else if(type==2)//绕Y轴旋转
		{
			float y_rotate_Matrice[3][3] = { {cos(angle), 0, sin(angle)}, {0, 1, 0}, {-sin(angle), 0, cos(angle)} };
			multiplyMatrices(y_rotate_Matrice[0],in_pose[0],out_pose[0],3);  //旋转得左乘
		}
        else if(type==3)//绕Z轴旋转
		{
			float z_rotate_Matrice[3][3] = { {cos(angle), -sin(angle), 0}, {sin(angle), cos(angle), 0}, {0, 0, 1} };
			multiplyMatrices(z_rotate_Matrice[0],in_pose[0],out_pose[0],3);  //旋转得左乘	
		}
}

