function cfg = aircraft3_init_defaults()
%AIRCRAFT3_INIT_DEFAULTS 日常初始化和批处理入口共用的默认工况。
cfg.Mode = "natural_anhedral";
cfg.EnableJointCY = true;       % 使用离线标定的相对滚转侧力修正
cfg.TrimAirspeed_mps = 10;
cfg.PositionNED_m = [0;0;-100];
cfg.Heading_deg = 0;
cfg.JointGuess_deg = [];
cfg.JointFixed_deg = [];
cfg.JointPerturb_deg = [0;0];
cfg.SpeedPerturb_mps = 0;
cfg.StopTime_s = 2;
cfg.StepSize_s = 0.005;
end
