classdef UniformTorqueAgent < rl.agent.CustomAgent
    % Sample the finite action set uniformly, independent of observation.
    properties (Access = private)
        ActionStream
        StepTime
        Torques
    end

    methods
        function obj = UniformTorqueAgent(obsInfo,actInfo,Ts,seed)
            obj = obj@rl.agent.CustomAgent;
            obj.ObservationInfo_ = obsInfo;
            obj.ActionInfo_ = actInfo;
            obj.StepTime = Ts;
            obj.Torques = actInfo.Elements;
            obj.ActionStream = RandStream('mt19937ar','Seed',seed);
        end
    end

    methods (Access = protected)
        function action = getActionImpl(obj,~)
            index = randi(obj.ActionStream,numel(obj.Torques));
            action = {obj.Torques(index)};
        end

        function action = getActionWithExplorationImpl(obj,observation)
            action = getActionImpl(obj,observation);
        end

        function learnImpl(~,~)
            % A fixed random baseline has no learnable parameters.
        end

        function Ts = getSampleTime_(obj)
            Ts = obj.StepTime;
        end

        function obj = setSampleTime_(obj,Ts)
            obj.StepTime = Ts;
        end
    end
end
