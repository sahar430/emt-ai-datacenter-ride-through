% step5_dommel_RL.m  --  EMT solver by hand (Dommel / trapezoidal)
V = 100; f = 60; w = 2*pi*f;
R  = 1.01;        % 1 ohm + 0.01 ohm breaker Ron (to match Simulink)
L  = 10e-3;
dt = 50e-6; T = 0.1;
tc = 1/60 + 75.14/360/60;        % breaker closing time

t  = 0:dt:T;
i  = zeros(size(t));
RL = 2*L/dt;      % companion resistance of the inductor
Ih = 0;           % history current source

for k = 1:length(t)
    vs = V*sin(w*t(k));
    if t(k) < tc
        i(k) = 0; Ih = 0;
        continue
    end
    i(k) = (vs + RL*Ih) / (R + RL);
    vL = vs - R*i(k);
    Ih = i(k) + vL/RL;
end

plot(t, i); grid on; xlabel('t (s)'); ylabel('i (A)');
[pk, idx] = max(i(t < tc + 1/60));
fprintf('First peak = %.2f A at t = %.4f s\n', pk, t(idx));