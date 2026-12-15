clear;
clc;

pkg load control;

A = [0 1;
     10 1];

B = [0;
     1];

Q = [10 0;
     0 1];

R = 1;

[K, P, poles] = lqr(A, B, Q, R);

disp("LQR Gain K");
disp(K);

disp("Riccati Matrix P");
disp(P);

disp("Closed-loop Poles");
disp(poles);
