function animatePendulum(episode,rodLength,outputDir)
% Replay measured Simulink states, and export one animation frame if asked.
if nargin < 3
    outputDir = "";
end
fig = figure('Name','Lab 4 pendulum replay','Color','white', ...
    'Position',[100 100 620 560]);
ax = axes(fig);
hold(ax,'on');
axis(ax,'equal');
xlim(ax,[-1.45 1.45]*rodLength);
ylim(ax,[-1.35 1.40]*rodLength);
p = linspace(0,2*pi,200);
plot(ax,rodLength*sin(p),rodLength*cos(p),':','Color',[0.55 0.60 0.66], ...
    'LineWidth',1.2);
plot(ax,[0 0],[0 rodLength],'--','Color',[0.58 0.64 0.70],'LineWidth',1.4);
rod = plot(ax,[0 0],[0 rodLength],'-','Color',[0.04 0.32 0.56],'LineWidth',5);
bob = plot(ax,0,rodLength,'o','MarkerSize',20,'MarkerFaceColor',[0.05 0.59 0.59], ...
    'MarkerEdgeColor',[0.03 0.30 0.35],'LineWidth',1.5);
plot(ax,0,0,'ko','MarkerFaceColor',[0.15 0.19 0.24],'MarkerSize',9);
xlabel(ax,'Horizontal position (m)');
ylabel(ax,'Vertical position (m)');
grid(ax,'on');
box(ax,'on');
title(ax,sprintf('Inverted pendulum | episode %d',episode.Episode(1)));
info = subtitle(ax,'');
dt = median(diff(episode.Time_s));

if strlength(string(outputDir)) > 0
    frame = find(abs(episode.Theta_deg)>65,1);
    if isempty(frame)
        frame = height(episode);
    end
    updateFrame(frame);
    exportgraphics(fig,fullfile(outputDir,'pendulum_animation_frame.png'),'Resolution',160);
    close(fig);
else
    for frame = 1:height(episode)
        if ~isgraphics(fig)
            return;
        end
        updateFrame(frame);
        pause(dt);
    end
end

    function updateFrame(frame)
        x = rodLength*episode.SinTheta(frame);
        y = rodLength*episode.CosTheta(frame);
        set(rod,'XData',[0 x],'YData',[0 y]);
        set(bob,'XData',x,'YData',y);
        info.String = sprintf('t = %.2f s   |   θ = %+.1f°   |   ω = %+.2f rad/s', ...
            episode.Time_s(frame),episode.Theta_deg(frame),episode.Omega_rad_s(frame));
        drawnow;
    end
end
