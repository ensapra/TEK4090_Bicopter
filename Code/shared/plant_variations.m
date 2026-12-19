function [plants,names] = plant_variations(c)
% Plants for the gain study. See the parameter table in README.md.
names = ["Nominal" "Real part weights" "CAD arm length" "Author's rig"];
plants = repmat(c.model,1,4);

plants(2).inertia = 1.87e-4;
plants(2).gravity = 6.45e-3;
plants(2).restAngle = deg2rad(4.87);

plants(3).arm = 0.09;
plants(3).restAngle = deg2rad(3.23);

% Fitted to the author's 20 s open-loop record in Bicopter_Live.mlx.
plants(4).inertia = 1.87e-4;
plants(4).arm = 0.09;
plants(4).thrustPerPWM = 1.06e-3;
plants(4).damping = 4.5e-4;
plants(4).motorTau = 0.16;
plants(4).gravity = 3.74e-3;
plants(4).restAngle = 0;
end
