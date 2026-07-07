function plotOrientation(angl_own, angl_google, t)
% PLOTORIENTATION  Compare EKF and Google orientation estimates.
%
% Inputs are Euler angle arrays in radians with shape 3-by-N and a timestamp
% vector in seconds. The function plots the three angle components in degrees.

  if isempty(angl_own) || isempty(angl_google) || isempty(t)
    warning('No orientation data available for plotting.');
    return;
  end

  n = min([size(angl_own, 2), size(angl_google, 2), numel(t)]);
  if n == 0
    warning('No valid orientation samples available for plotting.');
    return;
  end

  t = t(1:n);
  own_deg = rad2deg(angl_own(:, 1:n));
  google_deg = rad2deg(angl_google(:, 1:n));
  labels = {'X-axis', 'Y-axis', 'Z-axis'};

  figure;
  for i = 1:3
    subplot(3, 1, i);
    plot(t, own_deg(i, :), 'b', 'LineWidth', 1.2);
    hold on;
    plot(t, google_deg(i, :), 'r--', 'LineWidth', 1.2);
    grid on;
    title(labels{i});
    ylabel('Angles [Degrees]');
    legend('EKF orientation', 'Google orientation');
  end

  xlabel('Time [s]');
  sgtitle('Performance comparison: Google and own EKF');
end
