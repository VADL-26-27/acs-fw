function unit_conversion = unit_conversions

unit_conversion = struct;

unit_conversion.ft_to_m = 0.3048;
unit_conversion.ft2_to_m2 = unit_conversion.ft_to_m^2;
unit_conversion.in_to_m = 1 / 39.3701;
unit_conversion.in2_to_m2 = unit_conversion.in_to_m^2;
unit_conversion.m_to_in = 1/unit_conversion.in_to_m;
unit_conversion.m_to_ft = 3.28084;
unit_conversion.m2_to_ft2 = unit_conversion.m_to_ft^2;
unit_conversion.lbm_to_kg = 0.453592;
unit_conversion.oz_to_kg = 0.02835;
unit_conversion.kg_to_lbm = 1/unit_conversion.lbm_to_kg;
unit_conversion.rad_to_deg = 57.2958;
unit_conversion.deg_to_rad = 1/unit_conversion.rad_to_deg;
unit_conversion.mph_to_mps = 0.44704;
unit_conversion.mph_to_fps = 1.467;
unit_conversion.mps2_to_G = 0.101971621;
unit_conversion.N_to_lbf = 0.2248089431;
unit_conversion.J_to_ftlbf = 0.737562;
unit_conversion.G_to_fps2 = 32.174;
unit_conversion.atm_to_Pa = 101325;
unit_conversion.Pa_to_atm = 1/unit_conversion.atm_to_Pa;
unit_conversion.lbft2_to_kgm2 = 0.04214011;
unit_conversion.mps_to_fps = 3.28084;