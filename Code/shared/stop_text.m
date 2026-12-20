function text = stop_text(status)
% Say what a negative board status means and what to do.
switch status
    case -1, text = 'The board stopped receiving commands. Check the Wi-Fi link.';
    case -2, text = 'The arm reached the angle limit. Reduce the gains or the excitation.';
    case -3, text = 'The resting angles do not fit the stops on the stand. Let the arm lie freely on one side and check the accelerometer axis.';
    case -5, text = 'The board read invalid sensor values. Check the IMU and restart the board.';
    case -6, text = 'The arm moved before the start, so the board had no zero for this run. Leave it still and run again.';
    case -7, text = 'The board rejected the run settings. Check the reference, excitation and durations.';
    case -9, text = 'The arm did not tip over at full PWM. Check for a swapped motor or sensor sign, a weak motor, a low battery or something blocking the arm.';
    case -10, text = 'The arm did not come to rest on its other side. Check that it can fall freely.';
    case -11, text = 'The controller could not lift the arm and hold it level. Check the gains, motors and battery.';
    otherwise, text = sprintf('Status %g.',status);
end
end
