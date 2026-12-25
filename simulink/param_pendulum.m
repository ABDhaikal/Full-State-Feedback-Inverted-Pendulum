format long g
% Konstanta
g = 9.81;                       % percepatan gravitasi [m/s^2]

% Hasil identifikasi (Identifikasi_Sistem_Inverted_Pendulum.docx)             
W0SQ  = 47.074;         % mgl/J dari uji ayun bebas [1/s^2]                                            
BP_J  = 0.0873;         % b_p/J gesek viskos poros [1/s]           
TC_J  = 0.2170;         % tau_c/J gesek Coulomb poros [rad/s^2]                      
C_V   = 16.834          % = b/(M+m) = 5.9016/0.35058, b dari least square 5 percobaan [1/s] (termasuk redaman GGL balik motor)
C_C   = 2.3009;         % = Fc/(M+m) = 0.8067/0.35058, dari least square 5 percobaan [m/s^2]
M = 0.32;               % massa cart SAJA [kg] 

% Pendulum (batang besi pejal homogen)
L     = 0.32;                   % panjang batang [m]
d_rod = 0.004;                  % diameter batang [m]
m     = 0.0306;                 % massa pendulum [kg]
m
l     = L/2;                    % jarak poros ke pusat massa [m]
J     = m*g*l/W0SQ;             % inersia terhadap poros dari hasil ukur [kg m^2] (termasuk hub encoder)
I     = J - m*l^2;              % inersia terhadap pusat massa [kg m^2]

% Gesekan (hasil identifikasi dikonversi ke satuan gaya/torsi)
b    = C_V*(M + m);             % gesek viskos cart [N s/m] (C_V diukur pada massa total cart + pendulum)
Fc   = C_C*(M + m);             % gesek Coulomb cart [N]
bp   = BP_J*J;                  % gesek viskos poros pendulum [N m s/rad]
tauc = TC_J*J;                  % gesek Coulomb poros pendulum [N m]

% Model linear di posisi tegak (phi = theta - pi)
% State s = [x; x_dot; phi; phi_dot], masukan u = F [N], keluaran y = [x; phi]
% Gesek Coulomb (Fc, tauc) tidak masuk model linear karena tidak kontinu
D0 = J*(M + m) - (m*l)^2;       % determinan matriks massa di posisi tegak [kg^2 m^2]

A = [0   1               0                    0;
     0  -J*b/D0          m^2*g*l^2/D0        -m*l*bp/D0;
     0   0               0                    1;
     0  -m*l*b/D0        (M + m)*m*g*l/D0    -(M + m)*bp/D0];

B = [0;
     J/D0;
     0;
     m*l/D0];

C = [1 0 0 0;                   % encoder posisi -> x
     0 0 1 0];                  % encoder sudut  -> phi

D = [0;
     0];

A
B
C
D

% Uji controllability (keterkendalian): Mc = [B  AB  A^2B  A^3B]
n  = size(A, 1);                % orde sistem
Mc = ctrb(A, B);
Mc
rank_Mc = rank(Mc);
rank_Mc
% catetan : ranknya 4 jadi full controll

% Uji observability (keteramatan): Mo = [C; CA; CA^2; CA^3]
Mo = obsv(A, C);
Mo
rank_Mo = rank(Mo);
rank_Mo 
% catetan : ranknya 4 jadi full observe

% Desain umpan balik keadaan menggunakan pole placement
desiredPoles = [-3+3j ,  -3-3j ,  -10 ,  -12 ];

K = place(A, B, desiredPoles);

K

% Bentuk diskrit (sampling program ESP32)
Ts = 0.005;                     % periode sampling [s] = 200 Hz

% Model diskrit dengan zero-order hold (PWM ditahan tetap selama 1 sampel)
sysd = c2d(ss(A, B, C, D), Ts, 'zoh');
Ad = sysd.A;
Bd = sysd.B;                    % C dan D tetap sama

Ad
Bd

% Uji controllability dan observability model diskrit
Mcd = ctrb(Ad, Bd);
rank_Mcd = rank(Mcd);
rank_Mcd

Mod = obsv(Ad, C);
rank_Mod = rank(Mod);
rank_Mod

% Pole yang diinginkan dipindah ke bidang-z: z = e^(s*Ts)
desiredPoles_z = exp(desiredPoles*Ts);

% Gain diskrit: u[k] = -Kd*s[k]
Kd = place(Ad, Bd, desiredPoles_z);

Kd

% Simulasi open loop: 
s0 = [0.02;                     
      0.05;                     
      deg2rad(3);               
      deg2rad(10)];             

C_sim = eye(4);
D_sim = zeros(4, 1);

% Simulasi closed loop
s_ref = [0;                     
         0;                     
         0;                     
         0];                    
s0_cl = [0.0687;                  
         -0.005;                  
         deg2rad(9.36);            
         deg2rad(-47.7)];           