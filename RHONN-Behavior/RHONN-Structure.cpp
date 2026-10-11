#include <iostream>
#include <cmath>
#include <fstream>
#include <vector>
#include <sys/time.h>

using namespace std;

double Sig(double ang);
long ObtenerTiempo();

int main()
{
    long inicio = ObtenerTiempo();
    double tiempoEnSegundos;
    long tiempoEnMicrosegundos;

    // Creating a variable to save the Recurrent High Order Neuronal Network (RHONN) behavior
    std::ofstream archivo("Graficos.csv");
    archivo << "t,x1,x2,x1Red,x2Red\n";

    // Initializing vectors and Matrix
    vector<double> x1 = {};
    vector<double> x2 = {};
    vector<double> time = {};
    vector<double> x1Red = {};
    vector<double> x2Red = {};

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

    // Assigning Variables
    const float W13 = 0.001;
    const int W21 = 1;
    const float R1 = 1e5;
    const float eta = 0.6;

    // Assignig Constants
    double HTPH = 0.0;
    double Mk = 0.0;
    double e_ident = 0.0;
    double e_ident2 = 0.0;

    // Creating the Vector "Time"
    for (float i = 0; i <= 10.01; i += 0.01)
    {
        time.push_back(i);
    }
    int vectorLenght = time.size();

    // Simulating the Drone Behavior
    for (int i = 0; i < vectorLenght; i++)
    {
        x1.push_back(2 * time.at(i) + 10 * sin(time.at(i)));
        x2.push_back(4 * time.at(i) + 10 * cos(time.at(i)));
    }

    // Assignig the Lenght of the Vector for the RHONN
    for (int i = 0; i < vectorLenght; i++)
    {
        x1Red.push_back(0);
        x2Red.push_back(0);
    }

    // ================================================
    // ==== Simulating Extended Filter Kalman =========
    // ================================================

    int k = 0;
    while (k < vectorLenght - 1)
    {
        //=============================
        //        Neuron 1
        //=============================

        // Filling the Matrix H1(2x1)
        // cout << "valores de H1:" << endl;
        H1[0][0] = Sig(x1.at(k));
        /*for(int i=0;i<2;i++){
            //cout << '[' << H1[i][0] << ']' << endl;
        }*/
        // cout << "\n";

        // Filling the Transposed Matrix H_t (1x2)
        // cout << "valores de H1 transpuesta:"<< endl;
        for (int i = 0; i < 2; i++)
        {
            H1_t[0][i] = H1[i][0];
            // cout << '[' << H1_t[0][i] << ']';
        }

        // Matrix Multiplication P * H
        // cout << "\n\n";
        // cout << "Matriz P * H" << endl;
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                PH[i][0] = (j == 1) ? P[i][j] * H1[j][0] + PH[i][0] : P[i][j] * H1[j][0];
            }
            // cout << '[' << PH[i][0] <<']'<< endl;
        }

        // cout << "\n";

        // Matrix Multiplication H_t * P * H
        for (int i = 0; i < 2; i++)
        {
            HTPH = (i == 1) ? H1_t[0][i] * PH[i][0] + HTPH : H1_t[0][i] * PH[i][0];
        }
        // cout << "H transpuesta * P * H = " << HTPH << "\n\n";

        // Obtaining the Scalar Mk
        Mk = 1 / (R1 + HTPH);
        // cout << "M1 = " << Mk <<"\n\n";

        // Calculating the Matrix K
        // cout << "Calculando Ki: " <<endl;
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                Ki[i][0] = (j == 1) ? (P[i][j] * H1[j][0]) + Ki[i][0] : P[i][j] * H1[j][0];
            }
            Ki[i][0] = Ki[i][0] * Mk;
            // cout <<'[' << Ki[i][0] <<']' << endl;
        }

        // cout << "\nERROR PLANTA - RED: \n";
        e_ident = x1.at(k) - x1Red.at(k);
        // cout << e_ident << "\n\n";

        // Calculating the Updated Weight of Neuron 1
        // cout << "Obtencion de los pesos W1:"<< endl;
        for (int i = 0; i < 2; i++)
        {
            W1[i][0] = (e_ident * Ki[i][0] * eta) + W1[i][0];
            // cout << "[" << W1[i][0] << "]\n";
        }
        // cout << "\n";

        // Updating the P Matrix
        // cout << "Calculo de Ki*H_t:\n";
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                KiHT[i][j] = Ki[i][0] * H1_t[0][j];
                // cout << "[" << KiHT[i][j] << "]";
            }
            // cout << '\n';
        }

        // Matrix Multiplication (2x2)
        // cout << "\nNuevos valores de P:\n";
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

        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                P[i][j] = P[i][j] - KiHTP[i][j] + Q[i][j];
                // cout << '[' << P[i][j] << ']';
            }
            // cout << '\n';
        }
        // cout << "\n";

        //=============================
        //        Neuron 2
        //=============================

        // Filling the Matrix H2(2x1)

        // cout << "valores de H2:" << endl;
        H2[0][0] = Sig(x2.at(k));
        /*for(int i=0;i<2;i++){
            cout << '[' << H2[i][0] << ']' << endl;
        }*/
        // cout << "\n";

        // Filling the Transposed Matrix H_t (1x2) H_t(1x2)
        // cout << "valores de H2 transpuesta:"<< endl;
        for (int i = 0; i < 2; i++)
        {
            H2_t[0][i] = H2[i][0];
            // cout << '[' << H2_t[0][i] << ']';
        }

        // Matrix Multiplication P * H
        // cout << "\n\n";
        // cout << "Matriz P * H" << endl;
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                PH[i][0] = (j == 1) ? P2[i][j] * H2[j][0] + PH[i][0] : P2[i][j] * H2[j][0];
            }
            // cout << '[' << PH[i][0] <<']'<< endl;
        }
        // cout << "\n";

        // Matrix Multiplication H_t * P * H
        for (int i = 0; i < 2; i++)
        {
            HTPH = (i == 1) ? H2_t[0][i] * PH[i][0] + HTPH : H2_t[0][i] * PH[i][0];
        }
        // cout << "H2 transpuesta * P * H = " << HTPH << "\n\n";

        // Obtaining the Scalar Mk
        Mk = 1 / (R1 + HTPH);
        // cout << "M2 = " << Mk <<"\n\n";

        // Calculating the Matrix K
        // cout << "Calculando K2: " <<endl;
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                Ki2[i][0] = (j == 1) ? (P2[i][j] * H2[j][0]) + Ki2[i][0] : P2[i][j] * H2[j][0];
            }
            Ki2[i][0] = Ki2[i][0] * Mk;
            // cout <<'[' << Ki2[i][0] <<']' << endl;
        }

        // cout << "\nERROR PLANTA - RED: \n";
        e_ident2 = x2.at(k) - x2Red.at(k);
        // cout << "\n" << e_ident2 << "\n\n";

        // Calculating the Updated Weight of Neuron 2
        // cout << "Obtencion de los pesos W2:"<< endl;
        for (int i = 0; i < 2; i++)
        {
            W2[i][0] = (e_ident2 * Ki2[i][0] * eta) + W2[i][0];
            // cout << "[" << W2[i][0] << "]\n";
        }
        // cout << "\n";

        // Updating the P Matrix
        // cout << "Calculo de Ki*H_t:\n";
        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                KiHT[i][j] = Ki2[i][0] * H2_t[0][j];
                // cout << "[" << KiHT[i][j] << "]";
            }
            // cout << '\n';
        }

        // Matrix Multiplication (2x2)
        // cout << "\nNuevos valores de P2:\n";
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

        for (int i = 0; i < 2; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                P2[i][j] = P2[i][j] - KiHTP[i][j] + Q[i][j];
                // cout << '[' << P2[i][j] << ']';
            }
            // cout << '\n';
        }

        // cout << "\n";

        //==============================================
        // Saving the Results of the RHONN into a vector
        //==============================================

        x1Red.at(k + 1) = W1[0][0] * Sig(x1.at(k)) + W1[1][0] + W13 * x2.at(k);
        x2Red.at(k + 1) = W21 * Sig(x2.at(k)) + W2[0][0];

        // Exporting Data onto .csv
        archivo << time.at(k) << "," << x1.at(k) << "," << x2.at(k) << "," << x1Red.at(k) << "," << x2Red.at(k) << "\n";

        k++;
    }

    // The next Lines Works to Measure the Processing Time
    long final = ObtenerTiempo();
    tiempoEnMicrosegundos = final - inicio;
    tiempoEnSegundos = tiempoEnMicrosegundos * pow(10, -6);
    cout << "El tiempo de ejecucion del programa es: " << tiempoEnSegundos << endl;
    cout << "Archivos exportados :)\n";

    archivo.close();
    return 0;
}

// Global Functions
double Sig(double ang)
{
    ang = tanh(ang);
    return ang;
}

long ObtenerTiempo()
{
    struct timeval inicio;
    gettimeofday(&inicio, NULL);
    return inicio.tv_sec * 1000000 + inicio.tv_usec;
}