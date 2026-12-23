classdef GazeboPacer < matlab.System
    properties(Nontunable)
        SampleTime      = 0.02;
        Timeout         = 15;
        ServerTimeout   = 2;
        DomainID        = 0;
        ResetOnStart    = false;
    end
    
    properties (Access = private)
        Node
        StepClient
        PauseClient
        ResetClient
        PauseRequest
    end
    
    methods(Access=private)

        function setPaused(obj,request)

            try
                response = call(obj.PauseClient,request,Timeout=obj.Timeout);
            catch ME
                error("error encountered while executing pause service cause " + ...
                    ME.message);
            end

            if ~response.success
                error("service failed with message: " + response.message);
            end 
         end
    end
    methods(Access=protected)
        function setupImpl(obj)
            obj.Node        = ros2node('/gazebo_pacer',obj.DomainID);
            
            obj.StepClient  = ros2svcclient(obj.Node, '/pacer/step',...
                'std_srvs/Trigger'); 
            obj.PauseClient = ros2svcclient(obj.Node, '/pacer/pause',...
                'std_srvs/SetBool');
            obj.ResetClient = ros2svcclient(obj.Node, '/pacer/reset',...
                'std_srvs/Trigger');

            obj.PauseRequest    = ros2message(obj.PauseClient);

            if waitForServer(obj.StepClient, Timeout=obj.ServerTimeout)
                disp("Step service is available")
            else
                error("Step service is unavailable")
            end
           
            if waitForServer(obj.PauseClient, Timeout=obj.ServerTimeout)
                disp("Pause service is available")
            else
                error("Pause service is unavailable")
            end
            
            if waitForServer(obj.ResetClient, Timeout=obj.ServerTimeout)
                disp("Reset service is available")
            else
                error("Reset service is unavailable")
            end
        end
        function stepImpl(obj)
        
            try
                response = call(obj.StepClient,Timeout=obj.Timeout);
            catch ME
                error("error encountered while executing step service cause " + ...
                    ME.message);
            end

            if ~response.success
                error("service failed with message: " + response.message);
            end     
        end
     
        function resetImpl(obj)
            
            if obj.ResetOnStart           
                try
                    response = call(obj.ResetClient,Timeout=obj.Timeout);
                catch ME
                    error("error encountered while executing reset service cause " + ...
                        ME.message);
                end
    
                if ~response.success
                    error("service failed with message: " + response.message);
                end
            else
                obj.PauseRequest.data = true;
                obj.setPaused(obj.PauseRequest);
            end
        end

        function sts = getSampleTimeImpl(obj)
                
                 sts = createSampleTime(obj,'Type','Discrete',...
                    'SampleTime',obj.SampleTime,'OffsetTime',0.0);

        end
        
        function releaseImpl(obj)
        
            obj.StepClient   = [];
            obj.ResetClient  = [];
            obj.PauseRequest = [];
            obj.PauseClient  = [];
            obj.Node         = [];
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl
            simMode = "Interpreted execution";
        end
    end
end
