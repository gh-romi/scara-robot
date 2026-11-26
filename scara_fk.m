function [x, y] = scara_fk(th1, th2, kin)
%SCARA_FK  Přímá kinematika (forward kinematics) 2kloubové SCARA v rovině.
%
%   [x, y] = scara_fk(theta, theta_2, scara_kin)
%
%   th1, th2 ... úhly motorů M1 a M2 [°] (jako signály theta, theta_2; skaláry nebo
%                vektory stejné délky)
%   kin      ... struktura scara_kin z constants.m (L1, L2, dir, off)
%   x, y     ... poloha špičky (fixy) [m] v souřadnicích základny
%
%   Konvence: q = dir * theta + off; q = 0 -> rameno podél +x, kladně proti směru
%   hodinových ručiček při pohledu shora; q2 je úhel ramene 2 vůči rameni 1.

q1 = kin.dir(1) * th1 + kin.off(1);          % úhel kloubu 1 [°]
q2 = kin.dir(2) * th2 + kin.off(2);          % úhel kloubu 2 vůči rameni 1 [°]
x = kin.L1 * cosd(q1) + kin.L2 * cosd(q1 + q2);
y = kin.L1 * sind(q1) + kin.L2 * sind(q1 + q2);
end
