// Historical tuning only. Match the independent clamps from the acceleration-sum trials.
  const float center = trial(7) ? 0.0f : (left - right) / 3.0f;
  const float az[] = {center, center - left, center + right};
  const float v = sample.rollAirspeed;
  const float ratio = finiteRollValue(v) && v > 0 ? constrain(v, 8.0f, 20.0f) / 10.0f : 1.0f;
  const float step = Units::toRadians(800) * sample.imu.dt;
  for (int j = 0; j < 3; ++j) {
    out.estimatedRad[j] = position[j];
    const float delta = az[j] / (effectiveness[j] * ratio * ratio);
    const float target = constrain(position[j] + delta, -up, down);
    previous[j] += constrain(target - previous[j], -step, step);
    out.deflectionRad[j] = previous[j];
  }
