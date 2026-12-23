import rclpy

from rclpy.node import Node
from std_srvs.srv import Trigger, SetBool
from ros_gz_interfaces.srv import ControlWorld

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from ros_gz_interfaces.msg import WorldStatistics

from threading import Condition

class GazeboPacerBridge(Node):

    def __init__(self):
        super().__init__('gazebo_pacer_bridge')

        # the odom frequency is 50hz and timer step is 1ms so 20 is to match odom frequency
        self.num_physicSteps = 20 
        self.physicsStep_ns = 10**6

        self.pauseStatus = None
        self.simTime = None
        # self.resetStatus = None

        # self.clockCondition = Condition()
        # self.pauseCondition = Condition()
        # self.resetCondition = Condition()
        self.stateCondition = Condition()

        clock_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        pause_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )


        self.cw_callback_group      = MutuallyExclusiveCallbackGroup()
        self.trig_callback_group    = MutuallyExclusiveCallbackGroup()
        self.clock_callback_group   = MutuallyExclusiveCallbackGroup()
        self.pause_callback_group   = MutuallyExclusiveCallbackGroup()

        self.controlWorldsrv = self.create_client(ControlWorld, '/world/lmr2_world/control', 
                    callback_group=self.cw_callback_group)

        self.triggersrv = self.create_service(Trigger, '/pacer/step', self.stepsrv_callback,
                    callback_group=self.trig_callback_group)

        self.pausesrv = self.create_service(SetBool, '/pacer/pause', self.pausesrv_callback,
                    callback_group=self.trig_callback_group)

        self.resetsrv = self.create_service(Trigger, '/pacer/reset', self.reset_callback,
                    callback_group=self.trig_callback_group,)


        self.clockSubscriber = self.create_subscription(Clock, '/clock', self.clock_callback,
                    clock_qos, callback_group=self.clock_callback_group)

        self.pauseCallback = self.create_subscription(WorldStatistics, '/world/lmr2_world/stats', self.pause_callback,
                    pause_qos, callback_group=self.pause_callback_group)


    def stepsrv_callback(self, request, response):

        if self.controlWorldsrv.wait_for_service(timeout_sec=2.0):

            # with self.pauseCondition:
            with self.stateCondition:
                if not self.pauseStatus:
                    response.success = False
                    response.message = 'Gazeboo is not paused'  
                    return response
            # with self.clockCondition:
                if self.simTime is not None:
                    target_simTime = self.simTime + (self.physicsStep_ns * self.num_physicSteps)
                else:
                    response.success = False
                    response.message = 'Received clock is None' 
                    return response

            gz_request = ControlWorld.Request()

            gz_request.world_control.pause = True
            gz_request.world_control.step = False

            gz_request.world_control.multi_step = self.num_physicSteps

            try:
                self.gz_response = self.controlWorldsrv.call(gz_request, timeout_sec=5.0) 

                if self.gz_response.success:  
                    # with self.clockCondition:
                    with self.stateCondition:
                        # result = self.clockCondition.wait_for(
                        result = self.stateCondition.wait_for(
                            lambda: self.simTime >= target_simTime,
                            timeout=5.0
                        )   
                        if result:  
                            if self.simTime == target_simTime:            
                                response.success = True
                                response.message = 'Request received succesfully'
                            elif self.simTime > target_simTime:
                                response.success = False
                                response.message = 'Request handled with overshoot'

                        else:
                            response.success = False
                            response.message = 'Simulation did not reach target time before timeout'
                else:
                    response.success = False
                    response.message = 'Request Failed'

            except TimeoutError:
                response.success = False
                response.message = 'Timed out in receiving controlworld service response'
            except Exception as e :
                e = str(e)
                response.success = False
                response.message = f'Something went wrong error is {e} '  
        else:
            response.success = False
            response.message = 'Service unavailable'

        return response

    def clock_callback(self, msg):

        # with self.clockCondition:
        with self.stateCondition:
            sec = msg.clock.sec
            nanosec = msg.clock.nanosec
            self.simTime = (sec*10**9) + nanosec
            # self.clockCondition.notify_all()
            self.stateCondition.notify_all()

    def pausesrv_callback(self, request, response):

        if self.controlWorldsrv.wait_for_service(timeout_sec=2.0):
            # with self.pauseCondition:
            with self.stateCondition:
                if self.pauseStatus is not None:
                    gz_request = ControlWorld.Request()
                    gz_request.world_control.pause = request.data
                else:
                    response.success = False
                    response.message = 'Received pause status is None' 
                    return response

            try:
                self.gz_response = self.controlWorldsrv.call(gz_request, timeout_sec=5.0) 

                if self.gz_response.success:  
                    # with self.pauseCondition:
                    with self.stateCondition:
                        # result = self.pauseCondition.wait_for(
                        result = self.stateCondition.wait_for(
                            lambda: self.pauseStatus == request.data,
                            timeout=5.0
                        )   
                        if result:             
                            response.success = True
                            response.message = 'Request received succesfully'

                        else:
                            response.success = False
                            response.message = 'Simulation did not reach requested pause status'
                else:
                    response.success = False
                    response.message = 'Request Failed'

            except TimeoutError:
                response.success = False
                response.message = 'Timed out in receiving controlworld service response'
            except Exception as e :
                e = str(e)
                response.success = False
                response.message = f'Something went wrong error is {e} '          
        else:
            response.success = False
            response.message = 'Service unavailable'

        return response

    def pause_callback(self, msg):

        # with self.pauseCondition:
        with self.stateCondition:
            self.pauseStatus = msg.paused
            # self.pauseCondition.notify_all()
            self.stateCondition.notify_all()

    def reset_callback(self, request, response):

        if self.controlWorldsrv.wait_for_service(timeout_sec=2.0):              
            gz_request = ControlWorld.Request()

            gz_request.world_control.pause = True
            gz_request.world_control.reset.all = True

            try:
                self.gz_response = self.controlWorldsrv.call(gz_request, timeout_sec=5.0) 

                if self.gz_response.success:  
                    # with self.clockCondition:
                    #     clock_result = self.clockCondition.wait_for(
                    #         lambda: self.simTime == 0,
                    #         timeout=5.0
                    #     )
                    # with self.pauseCondition:
                    #     pause_result = self.pauseCondition.wait_for(
                    #         lambda: self.pauseStatus == True,
                    #         timeout=5.0
                    #     )
                    # result = clock_result and pause_result

                    with self.stateCondition:
                        result = self.stateCondition.wait_for(
                            lambda: self.simTime == 0 and self.pauseStatus == True,
                            timeout=5.0
                        )   
                        if result:            
                            response.success = True
                            response.message = 'Request received succesfully'

                        else:
                            response.success = False
                            response.message = 'Simulation did not reach requested reset state before timeout'
                else:
                    response.success = False
                    response.message = 'Request Failed'

            except TimeoutError:
                response.success = False
                response.message = 'Timed out in receiving controlworld service response'
            except Exception as e :
                e = str(e)
                response.success = False
                response.message = f'Something went wrong error is {e} '  
        else:
            response.success = False
            response.message = 'Service unavailable'

        return response

def main(args=None):

    rclpy.init(args=args)

    gazebo_pacer_bridge = GazeboPacerBridge()

    executor = MultiThreadedExecutor(num_threads=2)

    executor.add_node(gazebo_pacer_bridge)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        gazebo_pacer_bridge.destroy_node()
        rclpy.try_shutdown()