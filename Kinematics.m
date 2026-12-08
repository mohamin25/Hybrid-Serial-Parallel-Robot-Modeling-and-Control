L1 = 480; 
L2 = 360; 
H1 = 31;


t1 = 0;
t2=111.6;
t3=287.80;

theta = deg2rad([t1; -90+t2  ; -180 + t3]);
[p, T] = fk_rrr_3dof(theta, L1, L2, H1)



function [p, T] = fk_rrr_3dof(theta, L1, L2, H1)


theta1 = theta(1);
theta2 = theta(2);
theta3 = theta(3);

r = L1*cos(theta2) + L2*cos(theta2 + theta3);

px = H1 + r*cos(theta1);
py = r*sin(theta1);
pz =  L1*sin(theta2) + L2*sin(theta2 + theta3);

p = [px; py; pz];

c1 = cos(theta1); s1 = sin(theta1);
c23 = cos(theta2 + theta3); s23 = sin(theta2 + theta3);

R = [ c1*c23,  -s1,  c1*s23;
      s1*c23,   c1,  s1*s23;
      -s23,     0,   c23 ];

T = [R, p;
     0 0 0 1];
end

