function [xhat, meas] = filterTemplate(calAcc, calGyr, calMag)
% FILTERTEMPLATE  Real-time EKF orientation estimation from smartphone data.
%
% The filter uses a quaternion state and fuses gyroscope, accelerometer, and
% magnetometer measurements streamed from the Sensor Fusion smartphone app.
% The returned xhat struct contains the EKF estimates, while meas contains the
% raw sensor samples and Google's orientation estimate for comparison.
%
% Inputs are optional and kept for compatibility with the original template.

  %#ok<*INUSD>

  %% Setup necessary infrastructure
  import('com.liu.sensordata.*');

  %% Filter settings
  t0 = [];
  tkm1 = [];
  nx = 4;
  last_av_gyr = [NaN; NaN; NaN];

  Rw = diag([0.4926e-6, 0.3875e-6, 0.2113e-6]);
  Ra = diag([0.0593e-3, 0.1692e-3, 0.1083e-3]);
  Rm = diag([0.6829, 0.5601, 0.7018]);

  g0 = [-0.07765; 0.4429; 9.8555];
  m0 = [0; sqrt((-28.3327)^2 + (-3.3479)^2); -34.3627];

  alpha = 0.01;
  L_km1 = norm(m0);

  x = [1; 0; 0; 0];
  P = eye(nx, nx);

  xhat = struct('t', zeros(1, 0), ...
                'x', zeros(nx, 0), ...
                'P', zeros(nx, nx, 0));

  meas = struct('t', zeros(1, 0), ...
                'acc', zeros(3, 0), ...
                'gyr', zeros(3, 0), ...
                'mag', zeros(3, 0), ...
                'orient', zeros(4, 0));

  try
    %% Create data link
    server = StreamSensorDataReader(3400);
    sentinel = onCleanup(@() server.stop());

    server.start();

    figure(1);
    subplot(1, 2, 1);
    ownView = OrientationView('Own filter', gca);
    googleView = [];
    counter = 0;

    %% Filter loop
    while server.status()
      data = server.getNext(5);

      if isnan(data(1))
        continue;
      end

      t = data(1) / 1000;

      if isempty(t0)
        t0 = t;
        tkm1 = t;
      end

      T = t - tkm1;
      tkm1 = t;

      acc = data(1, 2:4)';
      if ~any(isnan(acc))
        if norm(acc) < 9.81 * 0.95 || norm(acc) > 9.81 * 1.05
          ownView.setAccDist(1);
        else
          [x, P] = mu_g(x, P, acc, Ra, g0);
          ownView.setAccDist(0);
        end
      end

      gyr = data(1, 5:7)';
      if ~any(isnan(gyr))
        last_av_gyr = gyr;
        [x, P] = tu_qw(x, P, gyr, T, Rw);
      else
        if any(isnan(last_av_gyr))
          last_av_gyr = [0; 0; 0];
        end

        [x, P] = tu_qw(x, P, last_av_gyr, T, Rw);
      end

      mag = data(1, 8:10)';
      if ~any(isnan(mag))
        mag_norm = norm(mag);
        L_k = (1 - alpha) * L_km1 + alpha * mag_norm;

        if mag_norm < 36 * 0.8 || mag_norm > 36 * 1.4
          ownView.setMagDist(1);
        else
          ownView.setMagDist(0);
          [x, P] = mu_m(x, P, mag, m0, Rm);
        end

        L_km1 = L_k;
      end

      orientation = data(1, 18:21)';

      if rem(counter, 10) == 0
        setOrientation(ownView, x(1:4));
        title(ownView, 'OWN', 'FontSize', 16);

        if ~any(isnan(orientation))
          if isempty(googleView)
            subplot(1, 2, 2);
            googleView = OrientationView('Google filter', gca);
          end

          setOrientation(googleView, orientation);
          title(googleView, 'GOOGLE', 'FontSize', 16);
        end
      end

      counter = counter + 1;

      xhat.x(:, end+1) = x;
      xhat.P(:, :, end+1) = P;
      xhat.t(end+1) = t - t0;

      meas.t(end+1) = t - t0;
      meas.acc(:, end+1) = acc;
      meas.gyr(:, end+1) = gyr;
      meas.mag(:, end+1) = mag;
      meas.orient(:, end+1) = orientation;
    end

    angl_own = q2euler(xhat.x);
    angl_google = q2euler(meas.orient);
    plotOrientation(angl_own, angl_google, xhat.t);

  catch e
    fprintf('Error: %s\n', e.message);
    fprintf(['Unsuccessful connecting to client!\n' ...
             'Make sure to start streaming from the phone after running this function!\n']);
  end
end
