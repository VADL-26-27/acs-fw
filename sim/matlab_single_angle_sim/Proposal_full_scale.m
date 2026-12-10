function [vehicle] = Proposal_full_scale(motor)
    uc = unit_conversions();

    %% Import motor
    [vehicle.L_motor, vehicle.D_motor, vehicle.m_motor0, vehicle.m_prop0, vehicle.was_motor_defined, vehicle.motortype] = motor_config(motor);

    %% Dry Section Masses
    vehicle.tail_section = 15 * uc.lbm_to_kg - vehicle.m_motor0;

    vehicle.recovery_section = 4 * uc.lbm_to_kg;

    vehicle.nose_cone_section = 2.4 * uc.lbm_to_kg;

    vehicle.payload = 12.6 * uc.lbm_to_kg;

    vehicle.recovery_hardware = 4 * uc.lbm_to_kg;

    vehicle.m_dry = vehicle.tail_section + vehicle.recovery_hardware + vehicle.recovery_section + vehicle.nose_cone_section + vehicle.payload + vehicle.m_motor0;

    vehicle.m_wet = vehicle.m_dry + vehicle.m_prop0;

    %% Vehicle Longitudinal Moment of Inertia
    vehicle.I_yy_wet = 172.73 * uc.lbft2_to_kgm2;

    vehicle.I_yy_dry = 148.73 * uc.lbft2_to_kgm2;

    %% Vehicle CG
    vehicle.CG_dry =  39.68 * uc.in_to_m; %based on ORK
    vehicle.CG_wet = 42.6473 * uc.in_to_m; %based on ORK

    %% Vehicle Geometry
    vehicle.d = 6.158 * uc.in_to_m; 
    vehicle.A = (pi/4) * vehicle.d.^2;
    vehicle.L = 81.25 * uc.in_to_m;

    %% Aerodynamics
    % Use barrowman assumptions -> C_nalpha is linear slope of C_n and alpha
    vehicle.C_Nalpha = 0.26;
    vehicle.Ascent_CD = 0.45;  %0.4083 %0.326
    vehicle.CP = 55.1933 * uc.in_to_m;
    vehicle.CD_tumbling = 0;

end