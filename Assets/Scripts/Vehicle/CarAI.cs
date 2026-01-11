using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using System;
using UnityStandardAssets.Vehicles.Car.Map;


namespace UnityStandardAssets.Vehicles.Car
{
    [RequireComponent(typeof(CarController))]
    public class CarAI : MonoBehaviour
    {
        private CarController m_Car; // the car controller we want to use
        private MapManager mapManager;
        private BoxCollider carCollider;
        public List<Node> optimalPath = new List<Node>();
        private int currentWaypointIndex = 0; // Index of the current waypoint the car is moving towards
        private float waypointThreshold = 5f; // Threshold to consider a waypoint as 'reached'
        public float maxVelocity = 200f; // The maximum velocity of the car
        float maxAcceleration = 5f; // Define the max acceleration rate (m/s^2)
        public float maxSteeringAngle = 45f; // The maximum steering angle in degrees
        public float wheelBase = 4f; // The distance between the front and rear axle
        public List<Vector3> my_path = new List<Vector3>(); // The path to follow
        private float previous_velo = 0f;
        private int _currentTargetIdx = 0; // Index of the current target waypoint.
        private Rigidbody rigidbody;
        private Vector3 previousVelocity;
        private float time;

        private float steerDirection;
        private float accelerationDirection;
        private float brake;
        private float handBrake;
        private bool crashed;
        private float crashTime;
        private float crashCheckTime;
        private float crashDirection;
        private Vector3 previousPosition;

        private void Start()
        {
            carCollider = gameObject.transform.Find("Colliders/ColliderBottom").gameObject.GetComponent<BoxCollider>();
            // get the car controller
            m_Car = GetComponent<CarController>();
            mapManager = FindObjectOfType<GameManager>().mapManager;
            // Get the Rigidbody component attached to the car
            rigidbody = GetComponent<Rigidbody>();
            previousVelocity = rigidbody.velocity;
            // Plan your path here
            Vector3 someLocalPosition = mapManager.grid.WorldToLocal(transform.position); // Position of car w.r.p map coordinate origin (not world global)
            // transform.localRotation;  Rotation w.r.p map coordinate origin (not world global)

            // This is how you access information about specific points
            var obstacleMap = mapManager.GetObstacleMap();
            obstacleMap.IsLocalPointTraversable(someLocalPosition);

            // Local to grid . See other methods for more.
            obstacleMap.grid.LocalToCell(someLocalPosition);

            // This is how you access a traversability grid or gameObjects in each cell.
            Dictionary<Vector2Int, ObstacleMap.Traversability> mapData = obstacleMap.traversabilityPerCell;
            Dictionary<Vector2Int, List<GameObject>> gameObjectsData = obstacleMap.gameGameObjectsPerCell;
            // Easy way to find all position vectors is either "Keys" in above dictionary or:
            foreach (var posThreeDim in obstacleMap.mapBounds.allPositionsWithin)
            {
                Vector2Int gridPos = new Vector2Int(posThreeDim.x, posThreeDim.z);
            }
            // If you need more details, feel free to check out the ObstacleMap class internals.


            // Replace the code below that makes a random path
            // ...

            Vector3 start_pos = mapManager.localStartPosition;
            Vector3 goal_pos = mapManager.localGoalPosition;

            List<Node> my_path1 = new List<Node>();
            List<Node> my_path2 = new List<Node>();
            var bbx_min = new Vector2(mapManager.GetObstacleMap().mapBounds.min.x, mapManager.GetObstacleMap().mapBounds.min.z);
            var bbx_max = new Vector2(mapManager.GetObstacleMap().mapBounds.max.x, mapManager.GetObstacleMap().mapBounds.max.z);

            var tree_start = new RRT(start_pos, bbx_min, bbx_max, goal_pos, mapManager);
            var tree_goal = new RRT(goal_pos, bbx_min, bbx_max, start_pos, mapManager);
            var node1 = tree_start.Get_rrt_tree();


            // Backtrack from the goal node to the start node
            while (node1 != null)
            {
                optimalPath.Add(node1);
                node1 = node1.Get_parent(); // Ensure your Node class has a method to get its parent
            }

            // Since we started from the goal, reverse to get the path from start to goal
            optimalPath.Reverse();


            // Now, plot this path
            Vector3 old_wp = mapManager.grid.LocalToWorld(optimalPath[0].GetPosition());

            foreach (Node node in optimalPath)
            {
                Vector3 nodePosition = mapManager.grid.LocalToWorld(node.GetPosition());


                // Check if the node has intermediate waypoints
                if (node.PathX != null && node.PathY != null)
                {
                    for (int i = 0; i < node.PathX.Length; i++)
                    {
                        Vector3 current_wp = new Vector3(node.PathX[i], 0, node.PathY[i]);
                        current_wp = mapManager.grid.LocalToWorld(current_wp); // Convert to world space if necessary
                        Debug.DrawRay(current_wp, Vector3.up * 2, Color.blue, duration: 10000);

                        my_path.Add(current_wp);
                        Debug.DrawLine(old_wp, current_wp, Color.red, 10000f);
                        old_wp = current_wp; // Update old_wp for the next iteration
                    }
                }

                else
                {
                    // For nodes without intermediate waypoints, just connect directly to the node's position
                    Vector3 current_wp = mapManager.grid.LocalToWorld(node.GetPosition());
                    my_path.Add(current_wp);
                    Debug.DrawRay(current_wp, Vector3.up * 2, Color.blue, duration: 10000);

                    Debug.DrawLine(old_wp, current_wp, Color.red, 10000f);
                    old_wp = current_wp;
                }
                if (!my_path.Contains(nodePosition))
                {
                    my_path.Add(nodePosition);
                }
            }
        }

        private void FixedUpdate()
        {
            // How to calculate if a physics collider overlaps another.
            var exampleObstacle = mapManager.GetObstacleMap().obstacleObjects[0];

            Vector3 currentPosition = transform.position;
            Vector3 nextWaypoint = new Vector3(my_path[_currentTargetIdx].x, my_path[_currentTargetIdx].y, my_path[_currentTargetIdx].z); // Keep car's current Y
            float currentOrientation = transform.eulerAngles.y;

            Vector3 directionToNextWaypoint = (nextWaypoint - currentPosition).normalized;
            float distanceToWaypoint = Vector3.Distance(currentPosition, nextWaypoint);

            // float targetOrientation = Mathf.Atan2(directionToNextWaypoint.z, directionToNextWaypoint.x) * Mathf.Rad2Deg - 90f;


            steerDirection = SteerInput(m_Car.transform.position, m_Car.transform.eulerAngles.y, nextWaypoint);
            if (Mathf.Abs(steerDirection) < 0.2f)
            {
                steerDirection = 0;
            }
            brake = 0;
            if (Mathf.Abs(steerDirection) > 0.8f && m_Car.CurrentSpeed > maxVelocity / 10)
            {
                accelerationDirection = 0;
                if (m_Car.CurrentSpeed > maxVelocity / 5)
                {
                    handBrake = 1;
                }
                else
                {
                    handBrake = 0;
                }
            }
            else
            {
                accelerationDirection = AccelerationInput(m_Car.transform.position, m_Car.transform.eulerAngles.y, nextWaypoint);
                handBrake = 0;
            }
            if (_currentTargetIdx < my_path.Count - 1)
            {
                int stepsToCheck = Mathf.Min(3 + (int)(m_Car.CurrentSpeed * 1.6f * 1.6f * m_Car.CurrentSpeed / 500), my_path.Count - 1 - _currentTargetIdx);
                for (int i = 1; i <= stepsToCheck; ++i)
                {
                    float steerCheck = SteerInput(m_Car.transform.position, m_Car.transform.eulerAngles.y, my_path[_currentTargetIdx + i]);
                    if (Mathf.Abs(steerCheck) > 0.8f && (m_Car.CurrentSpeed * 1.6f * 1.6f * m_Car.CurrentSpeed) >= Vector3.Distance(m_Car.transform.position, my_path[_currentTargetIdx + i]) * 250 * 0.8f)
                    {
                        accelerationDirection = 0;
                        brake = 1;
                        break;
                    }
                }
            }

            if (m_Car.CurrentSpeed >= maxVelocity)
            {
                accelerationDirection = 0;
            }

            if (accelerationDirection < 0)
            {
                m_Car.Move(-steerDirection, brake, accelerationDirection, handBrake);
            }
            else
            {
                m_Car.Move(steerDirection, accelerationDirection, -brake, handBrake);
            }



            crashTime += Time.deltaTime;
            if (crashTime <= 1f)
            {
                steerDirection = SteerInput(m_Car.transform.position, m_Car.transform.eulerAngles.y, nextWaypoint);
                if (crashDirection > 0)
                {
                    m_Car.Move(steerDirection, 1, 0, 0);
                }
                else
                {
                    m_Car.Move(-steerDirection, 0, -1, 0);
                }
            }
            else
            {
                crashTime = 0;
                crashed = false;
            }


            //Update point if close enough to current one
            if (Vector3.Distance(m_Car.transform.position, nextWaypoint) <= 5 + m_Car.CurrentSpeed / 40)
            {
                _currentTargetIdx = Mathf.Min(_currentTargetIdx + 1, my_path.Count - 1);
                nextWaypoint = my_path[_currentTargetIdx];
            }
            // Update the car's position and orientation
            /*currentPosition += new Vector3(xdot, 0f, zdot) * Time.fixedDeltaTime;
            currentOrientation += thetaDot * Mathf.Rad2Deg * Time.fixedDeltaTime; // Convert thetaDot to degrees

            // Set the car's position and orientation
            transform.position = currentPosition;
            transform.eulerAngles = new Vector3(0f, currentOrientation, 0f);*/

            // Check if close enough to the waypoint to consider it "reached"
            if (Vector3.Distance(currentPosition, nextWaypoint) < waypointThreshold)
            {
                if (_currentTargetIdx < my_path.Count - 1)
                {
                    // If not at the last waypoint, increment index to target the next waypoint

                    _currentTargetIdx++;

                }
                else
                {
                    // If at the last waypoint, stop the car with handbrake
                    m_Car.Move(0f, 0f, 0f, 1f);
                    return;
                }


            }

            m_Car.Move(steerDirection, accelerationDirection, accelerationDirection, 0f);
        }

        private float FindCarLength()
        {
            WheelCollider[] wheels = FindObjectsOfType<WheelCollider>();
            float maxValue = 0;
            float midValue = 0;
            for (int i = 1; i < wheels.Length; ++i)
            {
                if ((wheels[0].transform.position - wheels[i].transform.position).magnitude > maxValue)
                {
                    midValue = maxValue;
                    maxValue = (wheels[0].transform.position - wheels[i].transform.position).magnitude;
                }
            }
            return midValue;
        }
        private float SteerInput(Vector3 position, float theta, Vector3 point)
        {
            Vector3 direction = Quaternion.Euler(0, theta, 0) * Vector3.forward;
            Vector3 directionToPoint = point - position;
            float angle = Vector3.Angle(direction, directionToPoint) * Mathf.Sign(-direction.x * directionToPoint.z + direction.z * directionToPoint.x);
            float steerAngle = Mathf.Clamp(angle, -m_Car.m_MaximumSteerAngle, m_Car.m_MaximumSteerAngle) / m_Car.m_MaximumSteerAngle;
            return steerAngle;
        }

        //Determines acceleration which is used to determine v for the kinematic motion model
        private float AccelerationInput(Vector3 position, float theta, Vector3 point)
        {
            Vector3 direction = Quaternion.Euler(0, theta, 0) * Vector3.forward;
            Vector3 directionToPoint = point - position;
            return Mathf.Clamp(direction.x * directionToPoint.x + direction.z * directionToPoint.z, -1, 1);
        }

        public class Node
        {
            public Vector3 pos;
            public Vector3 GetPosition()
            {
                return pos;
            }
            public Node _parent;
            public List<Node> _children;
            public float[] Controls;
            public float Yaw;
            public float[] PathX;
            public float[] PathY;
            public float[] PathYaw;
            public int _node_id;

            public Node(int id, Vector3 pos)
            {
                this.pos = pos;
                this._node_id = id;
                this._children = new List<Node>();

            }
            public int Get_id()
            {
                return this._node_id;
            }
            public void Set_parent(Node new_parent)
            {

                if (new_parent != null)
                {
                    new_parent.Add_child(this);
                }

                this._parent = new_parent;
            }
            public Node Get_parent()
            {
                return this._parent;
            }
            public bool Has_parent()
            {
                return this._parent != null;
            }

            public void Add_child(Node new_child)
            {
                this._children.Add(new_child);
            }

            public void Erase_child(Node child)
            {
                if (this._children.Count > 0)
                {
                    this._children.Remove(child);
                }
            }

            public List<Node> Get_children()
            {
                return this._children;
            }


            public Vector3 Get_position()
            {
                return this.pos;
            }

            public void SetPosition(Vector3 pos)
            {
                this.pos = pos;
            }

            public void Set_controls(float[] controls)
            {
                this.Controls = controls;
            }
            public float[] Get_controls()
            {
                return this.Controls;
            }

            public void SetAngle(float angle)
            {
                this.Yaw = angle;
            }
            public double Get_angle()
            {
                return this.Yaw;
            }
        }

        public class RRT
        {
            private MapManager mapManager;

            public int _id = 0;
            public Stack<Node> _tree = new Stack<Node>();
            public float step = 0.005f;
            public float _max_curv;
            public Vector3 goal;
            public Vector2 _bbx_min;
            public Vector2 _bbx_max;
            public Node _root;
            public MapManager map;
            public float _max_l;
            public RRT(Vector3 root_position, Vector2 bbx_min, Vector2 bbx_max, Vector3 goal, MapManager map, float max_curv = 0.5f)
            {
                this.map = map;
                this._bbx_min = bbx_min;
                this._bbx_max = bbx_max;
                this._max_curv = max_curv;
                this.goal = goal;
                this._max_l = 5f;
                this._root = this.Create_new_node(root_position, 0);
                this.Insert(this._root, null);
            }

            public Node Sample(float[] angle_bounds)
            {

                var position = new Vector3(
                        UnityEngine.Random.Range(this._bbx_min.x, this._bbx_max.x), 0,
                        UnityEngine.Random.Range(this._bbx_min.y, this._bbx_max.y));

                var angle = UnityEngine.Random.Range(angle_bounds[0], angle_bounds[1]);
                return this.Create_new_node(position, angle);
            }

            public Node Create_new_node(Vector3 position, float angle)
            {
                var node = new Node(this._id, position);
                node.SetAngle(angle);
                this._id++;
                return node;
            }

            public Node Expand_tree(float[] angle_bounds)
            {
                var new_node = this.Sample(angle_bounds);

                return this.Extend(new_node);
            }

            public Node Extend(Node new_node)
            {
                Node closest_node = this.Get_closest(new_node);
                new_node.SetAngle(new_node.Yaw + closest_node.Yaw);
                /*var dist=Vector3.Distance(closest_node.Get_position(), new_node.Get_position());
                if (dist>this._max_l){
                    this.Restrict_distance(new_node,closest_node);
                }*/
                this.Insert(new_node, closest_node);
                return new_node;
            }


            public void Insert(Node node, Node parent)
            {
                this.Update(node, parent);
                this._tree.Push(node);
            }

            public void Update(Node node, Node new_parent)
            {
                node.Set_parent(new_parent);
            }


            public Node Get_closest(Node node)
            {
                //Get the closest node
                var position = node.Get_position();
                var closest_node = this._root;
                var dist = Mathf.Infinity;
                foreach (Node n in this._tree)
                {
                    if (Vector3.Distance(n.Get_position(), position) < dist)
                    {
                        dist = Vector3.Distance(n.Get_position(), position);
                        closest_node = n;
                    }
                }
                return closest_node;
            }
            public bool IsInObstacle(float x, float y, float[] trans)
            {
                float[] convertedXY = RotMat2D(trans[2], new Vector2(x, y));
                float xp = convertedXY[0] + trans[0];
                float yp = convertedXY[1] + trans[1];
                Vector3 myLocalPosition = new Vector3(xp, 0, yp);

                var obstacleMap = this.map.GetObstacleMap();

                try
                {
                    var t = obstacleMap.IsLocalPointTraversable(myLocalPosition);
                    // Debug.Log("is Traversable: " + t);   <-------------------------------------------
                    if (t == ObstacleMap.Traversability.Free || t == ObstacleMap.Traversability.Partial)
                    {
                        return false;
                    }
                    return true;
                }
                catch (KeyNotFoundException e)
                {
                    return true;
                }


            }

            public Node Restrict_distance(Node node, Node closest_node)
            {
                var origin = closest_node.Get_position();
                var direction = node.Get_position() - origin;
                var dist = Vector3.Distance(node.Get_position(), origin);
                if (dist > this._max_l)
                {
                    direction = this._max_l / dist * direction;
                    node.SetPosition(origin + direction);
                }

                return node;
            }


            public void Erase(Node node)
            {
                node.Get_parent().Erase_child(node);
                node.Set_parent(null);
                this._tree.Pop();
                this._id--;
            }

            public Node Get_rrt_tree()
            {
                var i = 0;
                var k = 5000;  // <----------------------------------------
                var node = this._root;
                float[] angle_bounds = { -Mathf.PI / 4, Mathf.PI / 4 };

                while (i < k)
                {
                    node = this.Expand_tree(angle_bounds);

                    var path_found = this.Steer(node);

                    if (!path_found)
                    {
                        this.Erase(node);
                        continue;
                    }
                    var norm = Vector3.Distance(node.Get_position(), this.goal);
                    if (norm < 1f) // the threshold to consider the goal as reached.
                    {
                        return node;
                    }
                    i++;
                }
                return node;
            }


            public bool Steer(Node node)
            {
                Node fromNode = node.Get_parent();

                var result = GetPath(
                    fromNode.pos.x, fromNode.pos.z, fromNode.Yaw,
                    node.pos.x, node.pos.z, node.Yaw, this._max_curv, step_size: this.step);

                if (result == null)
                {
                    return false;
                }

                var (pathX, pathY, pathYaw, controls) = result;

                node.SetPosition(new Vector3(pathX[pathX.Length - 1], 0, pathY[pathY.Length - 1]));
                node.SetAngle(pathYaw[pathYaw.Length - 1]);
                node.PathX = pathX;
                node.PathY = pathY;
                node.PathYaw = pathYaw;
                node.Controls = controls;

                return true;
            }

            public Tuple<float[], float[], float[], float[]> GetPath(float s_x, float s_y, float s_yaw, float g_x, float g_y, float g_yaw, float curvature, float step_size = 0.5f)
            {

                var leXY = new Vector2(g_x - s_x, g_y - s_y);
                var lRot = RotMat2D(s_yaw, leXY);
                var localGoalX = lRot[0];
                var localGoalY = lRot[1];
                var localGoalYaw = g_yaw - s_yaw;
                var trans = new float[] { s_x, s_y, -s_yaw };

                var result = DubinsFromOrigin(localGoalX, localGoalY, localGoalYaw, curvature, step_size, trans);

                if (result == null)
                {
                    return null;
                }

                var (lpX, lpY, lpYaw, controls) = result;

                for (int i = 0; i < lpX.Length; i++)
                {
                    var v = RotMat2D(-s_yaw, new Vector2(lpX[i], lpY[i]));
                    lpX[i] = v[0] + s_x;
                    lpY[i] = v[1] + s_y;
                    lpYaw[i] = AngleMod(lpYaw[i] + s_yaw);
                }



                return Tuple.Create(lpX, lpY, lpYaw, controls);
            }

            public Tuple<float[], float[], float[], float[]> DubinsFromOrigin(float x, float y, float yaw, float curvature, float step_size, float[] trans)
            {
                float dx = x;
                float dy = y;
                float d = Mathf.Sqrt(dx * dx + dy * dy) * curvature;

                float theta = Mod2Pi(Mathf.Atan2(dy, dx));
                float alpha = Mod2Pi(-theta);
                float beta = Mod2Pi(yaw - theta);

                float b_d1 = 0, b_d2 = 0, b_d3 = 0;
                string[] b_mode = { "L", "S", "L" };
                float bestCost = float.PositiveInfinity;
                var res = LSL(alpha, beta, d);
                if (res != null)
                {
                    var (d1, d2, d3, mode) = res;

                    float cost = (Mathf.Abs(d1) + Mathf.Abs(d2) + Mathf.Abs(d3));
                    if (bestCost > cost)
                    {
                        b_d1 = d1;
                        b_d2 = d2;
                        b_d3 = d3;
                        b_mode = mode;
                        bestCost = cost;
                    }

                }

                res = RSR(alpha, beta, d);
                if (res != null)
                {
                    var (d1, d2, d3, mode) = res;

                    float cost = (Mathf.Abs(d1) + Mathf.Abs(d2) + Mathf.Abs(d3));
                    if (bestCost > cost)
                    {
                        b_d1 = d1;
                        b_d2 = d2;
                        b_d3 = d3;
                        b_mode = mode;
                        bestCost = cost;
                    }

                }


                res = LSR(alpha, beta, d);
                if (res != null)
                {
                    var (d1, d2, d3, mode) = res;

                    float cost = (Mathf.Abs(d1) + Mathf.Abs(d2) + Mathf.Abs(d3));
                    if (bestCost > cost)
                    {
                        b_d1 = d1;
                        b_d2 = d2;
                        b_d3 = d3;
                        b_mode = mode;
                        bestCost = cost;
                    }
                }
                res = RSL(alpha, beta, d);
                if (res != null)
                {
                    var (d1, d2, d3, mode) = res;

                    float cost = (Mathf.Abs(d1) + Mathf.Abs(d2) + Mathf.Abs(d3));
                    if (bestCost > cost)
                    {
                        b_d1 = d1;
                        b_d2 = d2;
                        b_d3 = d3;
                        b_mode = mode;
                        bestCost = cost;
                    }
                }
                res = RLR(alpha, beta, d);
                if (res != null)
                {
                    var (d1, d2, d3, mode) = res;

                    float cost = (Mathf.Abs(d1) + Mathf.Abs(d2) + Mathf.Abs(d3));
                    if (bestCost > cost)
                    {
                        b_d1 = d1;
                        b_d2 = d2;
                        b_d3 = d3;
                        b_mode = mode;
                        bestCost = cost;
                    }
                }
                res = LRL(alpha, beta, d);
                if (res != null)
                {
                    var (d1, d2, d3, mode) = res;

                    float cost = (Mathf.Abs(d1) + Mathf.Abs(d2) + Mathf.Abs(d3));
                    if (bestCost > cost)
                    {
                        b_d1 = d1;
                        b_d2 = d2;
                        b_d3 = d3;
                        b_mode = mode;
                        bestCost = cost;
                    }
                }

                float[] lengths = { b_d1, b_d2, b_d3 };
                return GenerateLocalCourse(lengths, b_mode, step_size, trans);
            }

            public Tuple<float[], float[], float[], float[]> GenerateLocalCourse(float[] lengths, string[] modes, float step_size, float[] trans)
            {
                var controls = new float[0];
                var pX = new float[] { 0.0f };
                var pY = new float[] { 0.0f };
                var pYaw = new float[] { 0.0f };

                for (int i = 0; i < lengths.Length; i++)
                {
                    var mode = modes[i];
                    var length = lengths[i];

                    if (length == 0.0f)
                    {
                        continue;
                    }

                    float currentLength = 0;
                    while (Math.Abs(currentLength + step_size) < Math.Abs(length))
                    {
                        var res = Interpolate(mode, pX, pY, pYaw, step_size, trans);
                        if (res == null)
                        {
                            if (controls.Length - 1 / this.step > 0)
                            {
                                Array.Resize(ref pX, (int)(pX.Length - 1 / this.step));
                                Array.Resize(ref pY, (int)(pY.Length - 1 / this.step));
                                Array.Resize(ref pYaw, (int)(pYaw.Length - 1 / this.step));
                                Array.Resize(ref controls, (int)(controls.Length - 1 / this.step));
                                return Tuple.Create(pX, pY, pYaw, controls);
                            }
                            return null;
                        }

                        var (x, y, yaw, control) = res;
                        Array.Resize(ref pX, pX.Length + 1);
                        Array.Resize(ref pY, pY.Length + 1);
                        Array.Resize(ref pYaw, pYaw.Length + 1);
                        Array.Resize(ref controls, controls.Length + 1);

                        pX[pX.Length - 1] = x;
                        pY[pY.Length - 1] = y;
                        pYaw[pYaw.Length - 1] = yaw;
                        controls[controls.Length - 1] = control;

                        currentLength += step_size;
                    }
                }

                return Tuple.Create(pX, pY, pYaw, controls);
            }

            public Tuple<float, float, float, float> Interpolate(string mode, float[] pathX, float[] pathY, float[] pathYaw, float step_size, float[] trans)
            {
                if (mode == "S")
                {
                    var (xn, yn, thetan) = Step(pathX[pathX.Length - 1], pathY[pathY.Length - 1], pathYaw[pathYaw.Length - 1], 0, step_size);

                    if (!this.IsInObstacle(xn, yn, trans))
                    {
                        return Tuple.Create(xn, yn, thetan, 0.0f);

                    }
                }
                else if (mode == "L")
                {
                    var (xn, yn, thetan) = Step(pathX[pathX.Length - 1], pathY[pathY.Length - 1], pathYaw[pathYaw.Length - 1], Mathf.PI / 4, step_size);

                    if (!this.IsInObstacle(xn, yn, trans))
                    {
                        return Tuple.Create(xn, yn, thetan, Mathf.PI / 4);

                    }
                }
                else
                {
                    var (xn, yn, thetan) = Step(pathX[pathX.Length - 1], pathY[pathY.Length - 1], pathYaw[pathYaw.Length - 1], -Mathf.PI / 4, step_size);

                    if (!this.IsInObstacle(xn, yn, trans))
                    {
                        return Tuple.Create(xn, yn, thetan, -Mathf.PI / 4);
                    }
                }
                return null;
            }
            public Tuple<float, float, float> Step(float x, float y, float theta, float phi, float dt = 0.01f)
            {
                var dx = Mathf.Cos(theta);
                var dy = Mathf.Sin(theta);
                var dtheta = Mathf.Tan(phi);

                var xn = x + dt * dx;
                var yn = y + dt * dy;
                var thetan = theta + dt * dtheta;

                return new Tuple<float, float, float>(xn, yn, thetan);
            }
            public float AngleMod(float x, bool zeroTo2Pi = false)
            {

                float modAngle;

                if (zeroTo2Pi)
                {
                    modAngle = x % (2 * Mathf.PI);
                }
                else
                {
                    modAngle = (x + Mathf.PI) % (2 * Mathf.PI) - Mathf.PI;
                }


                return modAngle;
            }

            public float[] RotMat2D(float angle, Vector2 vec)
            {
                float[] R = new float[2];
                R[0] = vec.x * Mathf.Cos(angle) + vec.y * Mathf.Sin(angle);
                R[1] = -vec.x * Mathf.Sin(angle) + vec.y * Mathf.Cos(angle);

                return R;
            }

            public float Mod2Pi(float angle)
            {
                return AngleMod(angle, true);
            }

            private Tuple<float, float, float, float, float> CalcTrigFuncs(float alpha, float beta)
            {
                float sinA = Mathf.Sin(alpha);
                float sinB = Mathf.Sin(beta);
                float cosA = Mathf.Cos(alpha);
                float cosB = Mathf.Cos(beta);
                float cosAB = Mathf.Cos(alpha - beta);
                return Tuple.Create(sinA, sinB, cosA, cosB, cosAB);
            }

            private Tuple<float, float, float, string[]> LSL(float alpha, float beta, float d)
            {
                var trigFuncs = CalcTrigFuncs(alpha, beta);
                float sinA = trigFuncs.Item1;
                float sinB = trigFuncs.Item2;
                float cosA = trigFuncs.Item3;
                float cosB = trigFuncs.Item4;
                float cosAB = trigFuncs.Item5;

                string[] mode = { "L", "S", "L" };
                float pSquared = 2 + d * d - (2 * cosAB) + (2 * d * (sinA - sinB));

                if (pSquared < 0)
                {
                    return null;
                }

                float tmp = Mathf.Atan2((cosB - cosA), d + sinA - sinB);
                float d1 = Mod2Pi(-alpha + tmp);
                float d2 = Mathf.Sqrt(pSquared);
                float d3 = Mod2Pi(beta - tmp);

                return Tuple.Create(d1, d2, d3, mode);
            }

            private Tuple<float, float, float, string[]> RSR(float alpha, float beta, float d)
            {
                var trigFuncs = CalcTrigFuncs(alpha, beta);
                float sinA = trigFuncs.Item1;
                float sinB = trigFuncs.Item2;
                float cosA = trigFuncs.Item3;
                float cosB = trigFuncs.Item4;
                float cosAB = trigFuncs.Item5;

                string[] mode = { "R", "S", "R" };
                float pSquared = 2 + d * d - (2 * cosAB) + (2 * d * (sinB - sinA));

                if (pSquared < 0)
                {
                    return null;
                }

                float tmp = Mathf.Atan2((cosA - cosB), d - sinA + sinB);
                float d1 = Mod2Pi(alpha - tmp);
                float d2 = Mathf.Sqrt(pSquared);
                float d3 = Mod2Pi(-beta + tmp);

                return Tuple.Create(d1, d2, d3, mode);
            }

            private Tuple<float, float, float, string[]> LSR(float alpha, float beta, float d)
            {
                var trigFuncs = CalcTrigFuncs(alpha, beta);
                float sinA = trigFuncs.Item1;
                float sinB = trigFuncs.Item2;
                float cosA = trigFuncs.Item3;
                float cosB = trigFuncs.Item4;
                float cosAB = trigFuncs.Item5;

                string[] mode = { "L", "S", "R" };
                float pSquared = -2 + d * d + (2 * cosAB) + (2 * d * (sinA + sinB));

                if (pSquared < 0)
                {
                    return null;
                }

                float d1 = Mathf.Sqrt(pSquared);
                float tmp = Mathf.Atan2((-cosA - cosB), (d + sinA + sinB)) - Mathf.Atan2(-2.0f, d1);
                float d2 = Mod2Pi(-alpha + tmp);
                float d3 = Mod2Pi(-Mod2Pi(beta) + tmp);

                return Tuple.Create(d2, d1, d3, mode);
            }

            private Tuple<float, float, float, string[]> RSL(float alpha, float beta, float d)
            {
                var trigFuncs = CalcTrigFuncs(alpha, beta);
                float sinA = trigFuncs.Item1;
                float sinB = trigFuncs.Item2;
                float cosA = trigFuncs.Item3;
                float cosB = trigFuncs.Item4;
                float cosAB = trigFuncs.Item5;

                string[] mode = { "R", "S", "L" };
                float pSquared = d * d - 2 + (2 * cosAB) - (2 * d * (sinA + sinB));

                if (pSquared < 0)
                {
                    return null;
                }

                float d1 = Mathf.Sqrt(pSquared);
                float tmp = Mathf.Atan2((cosA + cosB), (d - sinA - sinB)) - Mathf.Atan2(2.0f, d1);
                float d2 = Mod2Pi(alpha - tmp);
                float d3 = Mod2Pi(beta - tmp);

                return Tuple.Create(d2, d1, d3, mode);
            }

            private Tuple<float, float, float, string[]> RLR(float alpha, float beta, float d)
            {
                var trigFuncs = CalcTrigFuncs(alpha, beta);
                float cosAB = trigFuncs.Item5;

                string[] mode = { "R", "L", "R" };
                float tmp = (6.0f - d * d + 2.0f * cosAB + 2.0f * d * (trigFuncs.Item1 - trigFuncs.Item2)) / 8.0f;

                if (Mathf.Abs(tmp) > 1.0f)
                {
                    return null;
                }

                float d2 = Mod2Pi(2 * Mathf.PI - Mathf.Acos(tmp));
                float d1 = Mod2Pi(alpha - Mathf.Atan2(trigFuncs.Item3 - trigFuncs.Item4, d - trigFuncs.Item1 + trigFuncs.Item2) + d2 / 2.0f);
                float d3 = Mod2Pi(alpha - beta - d1 + d2);

                return Tuple.Create(d1, d2, d3, mode);
            }

            private Tuple<float, float, float, string[]> LRL(float alpha, float beta, float d)
            {
                var trigFuncs = CalcTrigFuncs(alpha, beta);
                float cosAB = trigFuncs.Item4;

                string[] mode = { "L", "R", "L" };
                float tmp = (6.0f - d * d + 2.0f * cosAB + 2.0f * d * (-trigFuncs.Item1 + trigFuncs.Item2)) / 8.0f;

                if (Mathf.Abs(tmp) > 1.0f)
                {
                    return null;
                }

                float d2 = Mod2Pi(2 * Mathf.PI - Mathf.Acos(tmp));
                float d1 = Mod2Pi(-alpha - Mathf.Atan2(trigFuncs.Item3 - trigFuncs.Item4, d + trigFuncs.Item1 - trigFuncs.Item2) + d2 / 2.0f);
                float d3 = Mod2Pi(Mod2Pi(beta) - alpha - d1 + Mod2Pi(d2));

                return Tuple.Create(d1, d2, d3, mode);
            }

        }
    }

}