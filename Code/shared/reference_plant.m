function model = reference_plant(reference,motorFullScale)
% Reduce saved Live Script ARX models by matching dominant poles and DC gain.
switch reference
    case "virtual"
        % BiCopter_Simulation.mlx, saved sys = arx(dat,[6 6 0]).
        a = [1 -2.078 1.502 -0.2866 -0.06185 0.07798 -0.1371];
        b = [-0.0001768 0.002054 0.003166 0.001825 0.0009049 -0.0002519];
        dt = 0.1;
        % Match the project Simscape adapter: each motor sees half the PWM
        % difference, with 5 V full scale over 255 counts.
        inputPerPWM = motorFullScale/(2*255);
        source = "BiCopter_Simulation.mlx saved virtual ARX result";
    case "hardware"
        % Bicopter_Live.mlx in BiCopterLive.zip, saved G = arx(data,[16 16 0]).
        a = [1 -0.9821 0.1566 -0.4161 0.07741 -0.07631 0.216 -0.1787 ...
            0.2889 -0.3236 0.7307 -0.4879 -0.03635 -0.1115 0.02828 0.001326 0.1255];
        b = [-0.0001786 0.0001685 0.00006551 -0.0001274 0.0001883 ...
            -0.00002818 -0.00001096 0.000003434 -0.000002254 -0.000001668 ...
            -0.00005419 -0.0002337 0.0002492 0.0001118 -0.0002111 -0.0003117];
        dt = 0.01;
        % The tutorial adds and subtracts each input count at the two motors.
        % Align its input polarity to the project's positive-angle command.
        inputPerPWM = -0.5;
        source = "Bicopter_Live.mlx saved hardware ARX result";
    otherwise
        error('Bicopter:UnknownReference','Unknown plant reference: %s',reference);
end
z = roots(a);
s = log(complex(z))/dt;
oscillatory = s(imag(z) > 1e-8);
[~,index] = max(real(oscillatory));
dominant = oscillatory(index);
stiffness = abs(dominant)^2;
motorTau = [];
if reference == "virtual"
    % Retain the slow positive real pole in the virtual reference.
    motorTau = -dt/log(max(real(z(abs(imag(z)) < 1e-8 & real(z) > 0))));
end
model = struct('dampingRate',-2*real(dominant),'stiffness',stiffness, ...
    'angularGain',stiffness*sum(b)/sum(a)*inputPerPWM,'motorTau',motorTau, ...
    'restAngle',0,'identified',false,'source',source);
end
