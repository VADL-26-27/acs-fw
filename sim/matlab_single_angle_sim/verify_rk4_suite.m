function verify_rk4_suite()
%VERIFY_RK4_SUITE Check event accuracy, sample timing, and one-shot behavior.
    lut = acs_model.load_drag_table('CD_velo_chart.csv');
    [control, ~] = acs_controller('defaults', lut);
    model = control.model;
    initial = single([200; 75; 0]);
    vacuum = rk4_apogee(initial, 0, 0, model);
    assert(isa(vacuum, 'single') && isa(lut.cd, 'single'))
    assert(abs(vacuum - (200 + 75^2 / (2 * model.g))) < 0.005)
    assert(rk4_apogee(initial, model.dmax, 1, model) < ...
        rk4_apogee(initial, 0, 1, model))

    sampleTable = struct('ang', single([0, 1]), 'vel', single([10, 20]), ...
        'cd', single([1, 3; 5, 7]));
    cd = acs_model.drag_coefficient(single([0.49, 0.5, -0.51, 0.9]), ...
        single([15, 15, 15, 25]), sampleTable);
    assert(isequal(cd, single([2, 2, 6, 7])))

    model.dmax = deg2rad(single(50));
    listedAngle = deg2rad(single(45));
    target = rk4_apogee(initial, listedAngle, single(1), model);
    inputs = struct('altitude', initial(1), 'vertical_vel', initial(2), ...
        'fin_angle', initial(3), 'roll_rate', single(0), 'target_apogee', target);
    [command, predicted] = select_fin_angle(inputs, model, single(1));
    assert(command == listedAngle && predicted == target)

    for motor = ["K1800", "L1720"]
        [states, result] = run_full_flight(motor, 0, 1900, true, false);
        assert(states.dt == single(0.001))
        assert(isa(states.y, 'single') && isa(states.v_y, 'single'))
        assert(isa(states.imu.vertical_speed_mps, 'single'))
        assert(isa(result.apogee_ft, 'single'))
        assert(all(states.rho == acs_model.constant_density()))
        assert(all(abs(diff(states.imu.time_s) - 0.01) < 1e-5))
        assert(all(abs(diff(states.t(states.controller_tick)) - 0.05) < 1e-5))
        low = control.deploy_speed(1);
        high = control.deploy_speed(2);
        eligible = states.controller_tick & states.t >= states.t_burnout & ...
            states.v_y >= low & states.v_y <= high;
        decision = find(states.angle_selected_now);
        assert(isequal(decision, find(eligible, 1)))
        if ~isempty(decision)
            assert(result.decision_time_s >= result.burnout_time_s)
            assert(any(abs(abs(result.angle_deg) - rad2deg(lut.ang)) < 1e-4))
            assert(all(states.acs_cmd(decision:states.step_apogee) == result.angle_deg))
        end
        assert(~result.controller_fault)
    end

    states = run_full_flight("K1800", 5000, 1900, true, false);
    assert(~any(states.angle_selected_now) && all(states.acs_cmd == 0))
    states = run_full_flight("K1800", 0, 1900, false, false);
    assert(~any(states.controller_tick) && ~isempty(states.imu.time_s))
    disp('RK4 suite checks passed.')
end
