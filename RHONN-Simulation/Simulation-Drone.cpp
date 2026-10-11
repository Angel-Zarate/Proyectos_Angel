//------ LIBRERIAS ------
#include <iostream> // ESTANDAR C++
#include <cmath>    // FUNCIONES MATEMATICAS
#include <vector>   // USO DE VECTORES MODIFICABLES
#include <fstream>  // PARA LA OBTENCION DE ARCHVIOS CSV

using namespace std;
// CREACIÓN DE LA CLASE PARA DATOS CSV

double Sig(double ang);
double Deg2rad(int deg, float pi);
double SaturationMotors(double u_torque[][1], double ct, double d, double cq, float pi);

int main()
{
     // CREACIÓN DE LA CLASE PARA DATOS CSV
    std::ofstream archivosCSV("Graficos.csv");
    archivosCSV <<"t,ref,z,vz,zN,vzN,uk,err_z,err_vz,err_ref\n";

    //------ INICIALIZACION DE VECTORES ------
    vector<double> zk = {};    // VECTOR DE POSICION
    vector<double> vz = {};    // VECTOR DE VELOCIDAD
    vector<double> time = {};  // VECTOR DE TIEMPO
    vector<double> zRed = {};  // VECTOR DE POSICION SIGUIENTE
    vector<double> vzRed = {}; // VECTOR DE VELOCIDAD SIGUIENTE
    vector<double> uk = {};    // VECTOR DE ENTRADA
    vector<double> phi_t = {};
    vector<double> theta_t = {};
    vector<double> reference = {};

    //------ INICIALIZACION DE MATRICES ------
    double H1[2][1] = {
        {0.0},
        {1.0}};
    double H2[2][1] = {
        {0.0},
        {1.0}};
    double P[2][2] = {
        {1.0, 0.0},
        {0.0, 1.0}};
    double P2[2][2] = {
        {1.0, 0.0},
        {0.0, 1.0}};
    double H1_t[1][2] = {{0.0, 0.0}};
    double H2_t[1][2] = {{0.0, 0.0}};
    double PH[2][1] = {
        {0.0},
        {0.0}};
    double Ki[2][1] = {
        {0.0},
        {0.0}};
    double Ki2[2][1] = {
        {0.0},
        {0.0}};
    double W1[2][1] = {
        {0.0},
        {0.0}};
    double W2[2][1] = {
        {0.0},
        {0.0}};
    const double Q[2][2] = {
        {1e5, 0.0},
        {0.0, 1e5}};
    double KiHT[2][2] = {
        {0.0, 0.0},
        {0.0, 0.0}};
    double KiHTP[2][2] = {
        {0.0, 0.0},
        {0.0, 0.0}};
    double uTorque[4][1] = {
        0.0, 
        0.0, 
        0.0, 
        0.0};
    double uReal[4][1] = {
        {0.0},
        {0.0},
        {0.0},
        {0.0}};

    //------ INICIALIZACION DE CONSTANTES ------
    const float W13 = 0.001;
    const int W21 = 1;
    const float R1 = 1e5;
    const float eta = 0.6;
    const float T_sampling = 0.01;
    const float gravity = 9.81;
    const float mass = 0.468;
    const float cT = 2.980e-6; // Constante de fuerza
    const float cQ = 1.140e-7; // Constante de Torque reactivo
    const float kp = 2.0;
    const float kd = 0.3;
    const float PI = 3.1416;
    const float d = 0.225;

    //------ INICIALIZACION DE VARIABLES ------
    double HTPH = 0.0;
    double Mk = 0.0;
    double error_z = 0.0;
    double error_vz = 0.0;
    double error_uk_ref = 0.0;
    double uk_before = mass * gravity;
    double error_before = 0.0;
    double error_two_before = 0.0;
    //------ GUARDANDO EL TIEMPO CADA 0.01s HASTA 10s ------
    for (float i = 0; i <= 10.01; i += 0.01)
    {
        time.push_back(i);
    }
    int vectorLength = time.size();

    //------ AGREGANDO LA CANTIDAD DE DATOS A LOS VECTORES ------
    for (int i = 0; i < vectorLength; i++)
    {
        zRed.push_back(0);
        vzRed.push_back(0);
        zk.push_back(0);
        vz.push_back(0);
        uk.push_back(1 * mass * gravity);
        phi_t.push_back(Deg2rad(0, PI) * sin(time.at(i)));
        theta_t.push_back(Deg2rad(0, PI) * cos(time.at(i)));
    }

    //------ ASIGNANDO LA REFERENCIA COMO UNA ENTRADA AL ESCALON ------
    for (int i = 0; i < vectorLength; i++)
    {
        if (i >= round((vectorLength - 1) / 2))
            reference.push_back(5.0); 
        else
            reference.push_back(0.0);
    }

    //------ ASIGNANDO LAS CONSTANTES DE CONTROL PD ------
    double q0 = kp + kd / T_sampling;
    double q1 = -kp - (2 * kd) / T_sampling;
    double q2 = kd / T_sampling;

    // =========================================
    // ==== SIMULACION DEL CONTROL DEL DRON ====
    // =========================================
    
    int k = 0;
    while (k < vectorLength - 1)
    {

        //------ DINAMICA FISICA EN Z ------
        double phi = phi_t.at(k);
        double theta = theta_t.at(k);

        //------ DINAMICA EN LA VELOCIDAD Z ------
        double thrust = cos(phi) * cos(theta) * uk.at(k);
        double dvz = -gravity + (thrust) / mass;

        //------ DINAMICA DEL DRON ------
        zk.at(k + 1) = zk.at(k) + T_sampling * vz.at(k);
        vz.at(k + 1) = vz.at(k) + dvz * T_sampling;

        //=============================
        //  IDENTIFICADOR NEURONAL 1
        //=============================

        H1[0][0] = Sig(zk.at(k)); // SE GUARDA LA ACTIVACION DE LA RED EN H1

        //------ MATRIZ TRANSPUESTA H1_T ------
        for (int i = 0; i < 2; i++)
        {
            H1_t[0][i] = H1[i][0];
        }

        //------ MULTIPLICACION DE MATRICES P * H ------
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                PH[i][0] = (j == 1) ? P[i][j] * H1[j][0] + PH[i][0] : P[i][j] * H1[j][0];
            }
        }

        //------ MULTIPLICACION H1_T * PH ------
        for (int i = 0; i < 2; i++)
        {
            HTPH = (i == 1) ? H1_t[0][i] * PH[i][0] + HTPH : H1_t[0][i] * PH[i][0];
        }

        //------ OBTENIENDO EL VALOR DE M1 ------
        Mk = 1 / (R1 + HTPH);

        //------ OBTENIENDO MATRIZ K1 ------
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                Ki[i][0] = (j == 1) ? (P[i][j] * H1[j][0]) + Ki[i][0] : P[i][j] * H1[j][0];
            }
            Ki[i][0] = Ki[i][0] * Mk;
        }

        //------ OBTENIENDO EL ERROR REFERENCIA 1 - RED NEURONAL 1 ------
        error_z = zk.at(k) - zRed.at(k);

        //------ CALCULO DE PESOS W1 ------
        for (int i = 0; i < 2; i++)
        {
            W1[i][0] = (error_z * Ki[i][0] * eta) + W1[i][0];
        }

        //==== ACTUALIZACION DE P1 ====

        //----- MULTIPLICACION K1 * H_T -----
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                KiHT[i][j] = Ki[i][0] * H1_t[0][j];
            }
        }

        //----- MULTIPLICACION P1 * K1H_T-----
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                for (int k = 0; k < 2; k++)
                {
                    KiHTP[i][j] = (k == 1) ? KiHT[i][k] * P[k][j] + KiHTP[i][j] : KiHT[i][k] * P[k][j];
                }
            }
        }

        //----- SUMA ALGEBRAICA DE MATRICES Y ACTUALIZACION -----
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                P[i][j] = P[i][j] - KiHTP[i][j] + Q[i][j];
            }
        }

        //=============================
        //   IDENTIFICADOR NEURONAL 2
        //=============================

        H2[0][0] = Sig(vz.at(k)); // SE GUARDA LA ACTIVACION DE LA RED EN H2

        //------ MATRIZ TRANSPUESTA H2_T ------
        for (int i = 0; i < 2; i++)
        {
            H2_t[0][i] = H2[i][0];
        }

        //------ MULTIPLICACION DE MATRICES P * H ------
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                PH[i][0] = (j == 1) ? P2[i][j] * H2[j][0] + PH[i][0] : P2[i][j] * H2[j][0];
            }
        }

        //------ MULTIPLICACION H1_T * PH ------
        for (int i = 0; i < 2; i++)
        {
            HTPH = (i == 1) ? H2_t[0][i] * PH[i][0] + HTPH : H2_t[0][i] * PH[i][0];
        }

        //------ OBTENIENDO EL VALOR DE M2 ------
        Mk = 1 / (R1 + HTPH);

        //------ OBTENIENDO MATRIZ K2 ------
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                Ki2[i][0] = (j == 1) ? (P2[i][j] * H2[j][0]) + Ki2[i][0] : P2[i][j] * H2[j][0];
            }
            Ki2[i][0] = Ki2[i][0] * Mk;
        }

        //------ OBTENIENDO EL REFERENCIA 2 - RED NEURONAL 2 ------
        error_vz = vz.at(k) - vzRed.at(k);

        //------ CALCULO DE PESOS W2 ------
        for (int i = 0; i < 2; i++)
        {
            W2[i][0] = (error_vz * Ki2[i][0] * eta) + W2[i][0];
        }

        //==== ACTUALIZACION DE P1 ====

        //----- MULTIPLICACION K1 * H_T -----
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                KiHT[i][j] = Ki2[i][0] * H2_t[0][j];
            }
        }

        //----- MULTIPLICACION P1 * K1H_T-----
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                for (int k = 0; k < 2; k++)
                {
                    KiHTP[i][j] = (k == 1) ? KiHT[i][k] * P2[k][j] + KiHTP[i][j] : KiHT[i][k] * P2[k][j];
                }
            }
        }

        //----- SUMA ALGEBRAICA DE MATRICES Y ACTUALIZACION -----
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                P2[i][j] = P2[i][j] - KiHTP[i][j] + Q[i][j];
            }
        }

        //===============================
        // RESULTADOS DE LA RED NEURONAL
        //===============================

        zRed.at(k + 1) = W1[0][0] * Sig(zk.at(k)) + W1[1][0] + W13 * vz.at(k);
        vzRed.at(k + 1) = W21 * Sig(vz.at(k)) + W2[1][0] + W2[2][0] * uk.at(k);

        //===============================
        //          CONTROL PD
        //===============================

        // OBTENIENDO EL ERROR EN POSICIÓN
        error_uk_ref = reference.at(k) - zk.at(k);

        // SEÑAL ACCIÓN DE CONTROL
        uk.at(k) = uk_before + q0 * error_uk_ref + q1 * error_before + q2 * error_two_before;
        
        //----- SATURACIÓN A TRAVÉS DE LOS MOTORES -----
        uTorque[0][0] = uk.at(k);
        
        //----- EMPUJE REAL Y LAS VELOCIDADES ANGULARES -----
        uReal[0][0] = SaturationMotors(uTorque, cT, d, cQ, PI);
        uk[k + 1] = uReal[0][0];

        uk_before = uReal[0][0];
        error_two_before = error_before;
        error_before = error_uk_ref;

        //----- EXPORTACIÓN DE ARCHIVOS CSV -----
        archivosCSV << time.at(k) << "," << reference.at(k) << "," << zk.at(k) << "," << vz.at(k) << "," << zRed.at(k) << "," << vzRed.at(k) << ',' << uk.at(k) << "," << error_z << "," << error_vz << "," << error_uk_ref <<"\n";
        k++;
    }
    archivosCSV.close();
    return 0;
}

double Sig(double ang)
{
    ang = tanh(ang);
    return ang;
}

double Deg2rad(int deg, float pi)
{
    double rad = (1 / 180) * (deg * pi);
    return rad;
}

double SaturationMotors(double u_torque[][1], double ct, double d, double cq, float pi)
{
    double M[4][4] = {
        {ct, ct, ct, ct},
        {-d * ct, -d * ct, d * ct, d * ct},
        {-d * ct, d * ct, d * ct, -d * ct},
        {-cq, cq, -cq, cq}
    };
    double copyM[4][4];
    double eye[4][4] = {};
    double pivot = 0.0;
    double omega_square[4][1] = {0.0};
    double omega_motors[4][1] = {0.0};
    double u[4][1] = {0.0};

    // --- CREACION DE MATRIZ IDENTIDAD ---
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            copyM[i][j] = M[i][j];
            eye[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }

    // --- ELIMINACION GAUSS-JORDAN ---
    for(int i = 0; i < 4; i++)
    {
        int max_row = i;
        for(int k = i + 1; k < 4; k++){
            if(fabs(copyM[k][i] > fabs(copyM[max_row][i])))
             max_row = k;
        }

        if(max_row != i){
            for(int j = 0; j < 4; j++){
                swap(copyM[i][j], copyM[max_row][j]);
                swap(eye[i][j], eye[max_row][j]);
            }
        }

        double pivot = copyM[i][i];
        if (fabs(pivot) == 1e-9)
        {
            cout << "La matriz no tiene soluciones" << endl;
            return false;
        }

        for (int j = 0; j < 4; j++) // BUCLE PARA DIVIDIR FILAS ENTRE EL PIVOTE
        {
            copyM[i][j] /= pivot;
            eye[i][j] /= pivot;
        }

        for (int k = 0; k < 4; k++) // BUCLE PARA HACER CEROS LAS FILAS
        {
            if (k != i)
            {
                double factor = copyM[k][i];
                for (int j = 0; j < 4; j++)
                {
                    copyM[k][j] -= factor * copyM[i][j];
                    eye[k][j] -= factor * eye[i][j];
                }
            }
        }
    }

    // DESPEJE DE VELOCIDADES AL CUADRADO
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            omega_square[i][0] += eye[i][j] * u_torque[j][0];
        }
    }

    // LIMITES REALES DEL MOTOR
    int rpm_max = 12000;
    double rad_s_max = rpm_max * (2 * pi / 60);
    double max_omega_sq = pow(rad_s_max, 2);

    // SATURACION INFERIOR Y SUPERIOR
    for (int i = 0; i < 4; i++)
    {
        omega_square[i][0] = fmin(fmax(omega_square[i][0], 0), max_omega_sq);
        omega_motors[i][0] = sqrt(omega_square[i][0]);

    }

    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            u[i][0] += M[i][j] * pow(omega_motors[j][0], 2);
        }
    }
    
    return u[0][0];
}