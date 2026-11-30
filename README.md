clear; clc; close all;

%% 1. Quarter-Car System Parameters
ms = 250;         % Sprung mass (car body) [kg]
mu = 35;          % Unsprung mass (wheel) [kg]
ks = 16000;       % Suspension spring stiffness [N/m]
kt = 160000;      % Tire stiffness [N/m]

c_passive = 1200; % Standard fixed damper [N*s/m]
c_min = 400;      % Skyhook soft setting [N*s/m]
c_max = 3000;     % Skyhook stiff setting [N*s/m]

%% 2. Time-Domain Simulation (5 cm Curb Bump)
t_span = [0 4];
x0 = [0; 0; 0; 0];
road_bump = @(t) 0.05 * (t >= 0.5);

[t_pas, x_pas] = ode45(@(t, x) car_dynamics(t, x, ms, mu, ks, kt, c_passive, c_passive, road_bump, false), t_span, x0);
[t_sky, x_sky] = ode45(@(t, x) car_dynamics(t, x, ms, mu, ks, kt, c_min, c_max, road_bump, true), t_span, x0);

% Comfort Metric: Car Body Acceleration (m/s^2)
acc_pas = gradient(x_pas(:,2), t_pas);
acc_sky = gradient(x_sky(:,2), t_sky);

% Handling Metric: Dynamic Tire Deflection (zu - zr) in cm
tire_def_pas = (x_pas(:,3) - road_bump(t_pas)) * 100;
tire_def_sky = (x_sky(:,3) - road_bump(t_sky)) * 100;

%% 3. Print Quantitative Performance Metrics
fprintf('--- PERFORMANCE COMPARISON (Lower = Better) ---\n');
fprintf('Comfort (RMS Body Acceleration): Passive = %.3f m/s^2 | Skyhook = %.3f m/s^2\n', rms(acc_pas), rms(acc_sky));
fprintf('Handling (RMS Tire Deflection):  Passive = %.3f cm    | Skyhook = %.3f cm\n', rms(tire_def_pas), rms(tire_def_sky));

%% 4. Figure 1: Time-Domain Comfort & Handling Plots
figure('Name', 'Time-Domain Comfort & Handling', 'Color', 'w');

subplot(3,1,1);
plot(t_pas, road_bump(t_pas)*100, 'k--', 'LineWidth', 1.2); hold on;
plot(t_pas, x_pas(:,1)*100, 'r', 'LineWidth', 1.5);
plot(t_sky, x_sky(:,1)*100, 'b', 'LineWidth', 1.8);
title('1. Car Body Bounce');
ylabel('Pos (cm)');
legend('Road', 'Passive', 'Skyhook', 'Location', 'SouthEast');
grid on;

subplot(3,1,2);
plot(t_pas, acc_pas, 'r', 'LineWidth', 1.2); hold on;
plot(t_sky, acc_sky, 'b', 'LineWidth', 1.5);
title('2. Ride Comfort: Body Acceleration');
ylabel('Accel (m/s^2)');
legend('Passive', 'Skyhook');
grid on;

subplot(3,1,3);
plot(t_pas, tire_def_pas, 'r', 'LineWidth', 1.2); hold on;
plot(t_sky, tire_def_sky, 'b', 'LineWidth', 1.5);
title('3. Road Handling: Tire Deflection');
xlabel('Time (s)');
ylabel('Defl (cm)');
legend('Passive', 'Skyhook');
grid on;

%% 5. Figure 2: Toolbox-Free Laplace Bode Plot (Using s = j*w)
w = logspace(0, 2.3, 500); % Frequencies from 1 to ~200 rad/s
s = 1i * w;                % Laplace variable evaluated along imaginary axis

% Pure MATLAB Transfer Function Evaluation Zs(s)/Zr(s)
calc_mag_db = @(c) 20 * log10(abs( ...
    (kt .* (c.*s + ks)) ./ ...
    ((ms.*s.^2 + c.*s + ks).*(mu.*s.^2 + c.*s + ks + kt) - (c.*s + ks).^2) ...
));

mag_soft    = calc_mag_db(c_min);
mag_passive = calc_mag_db(c_passive);
mag_stiff   = calc_mag_db(c_max);

figure('Name', 'Laplace Bode Frequency Response', 'Color', 'w');
semilogx(w, mag_soft, 'g--', 'LineWidth', 1.5); hold on;
semilogx(w, mag_passive, 'r', 'LineWidth', 1.5);
semilogx(w, mag_stiff, 'b', 'LineWidth', 1.5);
title('Laplace Bode Plot: Damping vs. Frequency');
xlabel('Frequency (rad/s)');
ylabel('Magnitude (dB)');
legend('Soft (c_{min})', 'Passive', 'Stiff (c_{max})', 'Location', 'SouthWest');
grid on;

%% 6. Quarter-Car Differential Equations Function
function dxdt = car_dynamics(t, x, ms, mu, ks, kt, c_min, c_max, road_bump, is_skyhook)
    zs = x(1); zs_dot = x(2); zu = x(3); zu_dot = x(4);
    zr = road_bump(t);
    rel_vel = zs_dot - zu_dot;
    
    if is_skyhook
        if (zs_dot * rel_vel) > 0
            c = c_max;
        else
            c = c_min;
        end
    else
        c = c_min;
    end
    
    F_damper = c * rel_vel;
    F_spring = ks * (zs - zu);
    F_tire   = kt * (zu - zr);
    
    zs_ddot = (-F_spring - F_damper) / ms;
    zu_ddot = (F_spring + F_damper - F_tire) / mu;
    dxdt = [zs_dot; zs_ddot; zu_dot; zu_ddot];
end
