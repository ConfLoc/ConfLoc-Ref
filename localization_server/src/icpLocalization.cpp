#include "localization_server/icpLocalization.hpp"
using namespace std;
using namespace localizationServer;
using namespace tf2;
using namespace std::chrono_literals;
using std::placeholders::_1;

LocalizationServer::LocalizationServer():Node("icp_localization_server")
{
    // Initialization for frame lookup
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    map_frame = "map";
    lidar_frame = "lidar_link";

    // Data filtering    
    downSampleSize = 0.05;  //0.1
    // Voxelization map points
    mapDownsample_.setMinimumPointsNumberPerVoxel(1);                           // Since the size of grid-cell of map is 0.05(m)
    mapDownsample_.setLeafSize(downSampleSize, downSampleSize, downSampleSize);
    // Voxelization scan points
    scanDownsample_.setMinimumPointsNumberPerVoxel(1);  //in real robot: 3
    scanDownsample_.setLeafSize(downSampleSize, downSampleSize, downSampleSize);

    // ICP scan registration parameters
    maxCorrespondenceDistance = 1.0; //0.5;  // 2.0 (0.3 is ok)
    maxIteration = 10;  //10
    maxScoreFitnessDistance = 1.0;  // 1.0      
    maxCountMatchingDistance = 0.05; // 0.05

    // Localization evaluation parameters
    l_lost_threshold = 0.68;  //0.68
    l_lost_count_threshold = 6;
    l_lost_count = 0;
    l_delocalized_distance_threshold = 0.4;
    l_delocalized_angle_threshold = 0.1; // default 0.1

    // Save/Load the pose of the robot
    robotPosePath = "/home/nguyen241/robot_ws/src/localization_server/robotPose/robot_pose.yaml";
    YAML::Node config = YAML::LoadFile(robotPosePath);
    firstInitalPose = config["first_check"].as<bool>();     // Check the previous pose at the initialization, only one time. (Example, after power on the robot) 
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // Flags
    mapReceived = false;
    firstMapOnly = true;
    mapUpdate = false;              // Whether we update /map topic periodlly or not?
    partialMapExtracted = false;
    scanReceived = false;

    // Timelapse                     => LATER, detele these parameters, since timelapses should be replaced by the changes of robot translations and orientations
    //scanTime = 0.2;             // Default: 1 -> Only get new scan after every 1 second, -1 -> get all new scan data
    timeNow = rclcpp::Node::now();
    timeLast = rclcpp::Node::now();
    //currentTime = rclcpp::Node::now();
    //lastScanTime = rclcpp::Node::now();

    // Map subscription
    RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "Requesting a static map ...");
    mapTopic = "map";
    rclcpp::QoS qosLatching = rclcpp::QoS(rclcpp::KeepLast(1));
    qosLatching.transient_local();
    qosLatching.reliable();
    mapSub = this->create_subscription<nav_msgs::msg::OccupancyGrid>(mapTopic, qosLatching, std::bind(&LocalizationServer::mapCallback, this, _1));

    // Scan subscription
    auto sub_options = rclcpp::SubscriptionOptions();
    sub_options.callback_group = nullptr;
    sub_options.use_default_callbacks=false;
    sub_options.ignore_local_publications=false;
    scanSub = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::LaserScan>>(this,"scan",rmw_qos_profile_sensor_data, sub_options);
    scanSub->registerCallback(&LocalizationServer::scanCallback, this);

    // Robot velocity subscription
    feedVelSub = this->create_subscription<geometry_msgs::msg::Twist>("feed_vel", 10, std::bind(&LocalizationServer::feedVelCallback, this, _1));

    // AMCL pose subscription
    amclPoseSub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("amcl_pose", 1, std::bind(&LocalizationServer::amclPoseCallback, this, _1));

    // Publishers
    mapPointPub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_point",1);
    mapActivePointPub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_active_point",1);
    icpPointPub = this->create_publisher<sensor_msgs::msg::PointCloud2>("icp_point",1);
    localizationStatePub = this->create_publisher<localization_server_msgs::msg::LocalizationStates>("localization_states",2);

    matchingRate = this->create_wall_timer(100ms, std::bind(&LocalizationServer::icpLocalizationExecution, this));

    // For pose correction
    // Always load last good pose in .xml file for initializing the localization
    lastGoodPose = getLastPose();
    lastPose = lastGoodPose;       // Initialize last good pose after power on 
    newGoodCome = true;            // New good localization is came??? Inital value: true => for the first load 
    transDist = 0;
    rotDist = 0;
    newICP = true;                 // Start a new ICP ??? Inital value: true => for the first load
    
    lastStamp = rclcpp::Node::now();
    robotPoseReceived = false;
    notRelocalized = false; 
    checkAfterPub = false;
    numberOfCheck = 0;
    maxNumberOfCheck = 10;
    maxDistTolerance = 0.5;   // 0.3
    maxAngleTolerance = 0.1;  // 0.1
    timeWaitToPub = 2; //5s  2s is ok

    pub2AMCLInitial = false;

    robotPoseSub = this->create_subscription<geometry_msgs::msg::PoseStamped>("robot_pose", 10, std::bind(&LocalizationServer::robotPoseCallback, this, _1));
    initialPoseSub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10, std::bind(&LocalizationServer::initialPoseCallback, this, _1));
    lastInitalPosePub = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 5);
    amclCloudCompensation = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("amcl_cloud_compensate", 5);
}

LocalizationServer::~LocalizationServer()
{

}

void LocalizationServer::mapCallback(const nav_msgs::msg::OccupancyGrid &msg)
{
    if (firstMapOnly && mapReceived)
    {
        //RCLCPP_INFO(rclcpp::get_logger("Map Callback"), "Map Received ...");
        return;
    }

    RCLCPP_INFO(rclcpp::get_logger("Map Callback"), "Receiving the static map ...");

    if (msg.header.frame_id != map_frame)
    {
        RCLCPP_ERROR(rclcpp::get_logger("Localization Server"), "Received a map with frame %s, but not %s", msg.header.frame_id.c_str(), map_frame.c_str());
        return;
    }

    unsigned int size_x = msg.info.width, size_y = msg.info.height;
    RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "Received a %d x %d map at %f m/pix", size_x, size_y, msg.info.resolution);
    map_.resizeMap(size_x, size_y, msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y);

    // Convert map data to points
    if(mapPoint)
    {
        mapPoint->clear();
        mapPointDownSample->clear();
    }
    else
    {
        mapPoint = std::make_shared<PointCloud>();
        mapPointDownSample = std::make_shared<PointCloud>();
    }

    pcl_conversions::toPCL(msg.header, mapPoint->header);
    unsigned char * raw_map = map_.getCharMap();
    unsigned int index = 0, value = 0;
    double x, y;
    PointType p;
    for(unsigned int i = 0; i < size_y; ++i)
    {
        for(unsigned int j = 0; j < size_x; ++j)
        {
            value = msg.data.at(index);
            // Only extract occupied cells
            if(value == 100)
            {
                raw_map[index] = value;
                map_.mapToWorld(j, i, x, y);
                p.x = x;
                p.y = y;
                mapPoint->push_back(p);
            }
            ++index;
        }
    }

    // Process map points
    mapDownsample_.setInputCloud(mapPoint);
    mapDownsample_.filter(*mapPointDownSample);
    mapReceived = true;

    RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "Received a %d x %d map at %f m/pix",map_.getSizeInCellsX(), map_.getSizeInCellsY(), map_.getResolution());

    // Publish map point downsampled
    sensor_msgs::msg::PointCloud2 pubMsg;
    pcl::toROSMsg(*mapPointDownSample, pubMsg);
    mapPointPub->publish(pubMsg);
}

// === Get partial map using predicted pose of the robot ===
// Subscribe the current velocity of the robot to predict the pose of the LiDAR frame and extract partial map based on this predicted pose
void LocalizationServer::feedVelCallback(const geometry_msgs::msg::Twist &msg)
{
    std::lock_guard<std::recursive_mutex> cfl(mutex_);
    if (!mapReceived || !robotPoseReceived)
    {
        RCLCPP_WARN(rclcpp::get_logger("Pose Predict"), "Map is still not received ...");
        return;
    }

    float currentLinearVel = msg.linear.x;    
    float currentAngularVel = msg.angular.z;
   
    if (newGoodCome)
    {
        // Get the last good to reset prediction
        float x_last, y_last, z_last, w_last;
        std::tie(x_last, y_last, z_last, w_last) = lastGoodPose;
        tf2::Quaternion q;
        q.setZ(z_last);
        q.setW(w_last);
        float theta_last = tf2::getYaw(q);
        // Reset predictRoPose at this step, and continue to predict using current velocity until next good localization came
        predictRoPose = std::make_tuple(x_last, y_last, theta_last);
        //transDist = 0;
        //rotDist = 0;
        newGoodCome = false;    // Only update the intial value of prediction one time after new good came
    }
    float x_predict, y_predict, theta_predict;
    std::tie(x_predict, y_predict, theta_predict) = predictRoPose;

    timeNow = rclcpp::Node::now();
    double timeGap = (timeNow - timeLast).seconds();
    timeLast = timeNow;
    double deltaX = currentLinearVel*std::cos(theta_predict + currentAngularVel/2.0)*timeGap;
    double deltaY = currentLinearVel*std::sin(theta_predict + currentAngularVel/2.0)*timeGap;
    x_predict += deltaX;    
    y_predict += deltaY;    
    theta_predict += currentAngularVel*timeGap;

    transDist += sqrt(deltaX*deltaX + deltaY*deltaY);
    rotDist += currentAngularVel*timeGap;

    predictRoPose = std::make_tuple(x_predict, y_predict, theta_predict);

    // Only update pose of ICP after (transDist || rotDist) while ICP run continously
    // Normally, ICP do not need to be updated if the current localization is good => check again the publishLastICP
    // => Just publish ICP when the error is big => to correct the localization ??? 
    if (newICP == false && (transDist > 0.5 || rotDist > 0.2))   
    {
        transDist = 0;
        rotDist = 0;
        newICP = true;
    }
    // If we consider the virtual 2D scan in the predicted pose of the lidar frame => add the distance from lidar to the robot origin
    double ro2Li = 0.36; // [TEMPORARILY] The length from the origin of the robot to the lidar
    x_predict += ro2Li*std::cos(theta_predict);
    y_predict += ro2Li*std::sin(theta_predict);
    //RCLCPP_WARN(rclcpp::get_logger("Pose Predict"), "current:%f %f %f, predict: %f %f %f",x_last, y_last, theta_last, x_predict, y_predict, theta_predict);
    std::tuple<float, float, float> partialExtractPose = std::make_tuple(x_predict, y_predict, theta_predict);
    extractPartialMap(partialExtractPose);     // Partial Map Extraction should be conducted here or in a new thread   ????????
    rclcpp::sleep_for(std::chrono::milliseconds(50));
}

void LocalizationServer::extractPartialMap(const std::tuple<float, float, float> &currentEulerPose)
{
    float x_now, y_now, theta_now;
    std::tie(x_now, y_now, theta_now) = currentEulerPose;
    //==================================================================================
    // Get a partial map 
    unsigned x_ind, y_ind;                          // The current position of the robot is in which cell of the map? 
    map_.worldToMap(x_now, y_now, x_ind, y_ind);    // To check the index of current position in the map
    //RCLCPP_WARN(rclcpp::get_logger(""), "map index:%d %d",x_ind, y_ind);
    float virtualMax = 50.0;     // Temporarily set to 8.0 (m)
    float virtualMin = 0.5;     // Temporarily set to 0.5 (m)
    unsigned indexExpand;
    indexExpand = unsigned(virtualMax/map_.getResolution());
    unsigned xMinIndex = std::max(0, int(x_ind - indexExpand));
    unsigned xMaxIndex = std::min(map_.getSizeInCellsX(), x_ind + indexExpand);
    unsigned yMinIndex = std::max(0, int(y_ind - indexExpand));
    unsigned yMaxIndex = std::min(map_.getSizeInCellsY(), y_ind + indexExpand);
    //==================================================================================

    // Convert partial map data to active points without transformations
    if(mapActivePoint)
    {
        mapActivePoint->clear();
        mapActivePointDownSample->clear();
        mapActivePointICP->clear();
    }
    else
    {
        mapActivePoint = std::make_shared<PointCloud>();
        mapActivePointDownSample = std::make_shared<PointCloud>();
        mapActivePointICP = std::make_shared<PointCloud>();
    }

    std_msgs::msg::Header pcl_header;
    rclcpp::Time tmpStamp {0, 0, RCL_ROS_TIME};
    tmpStamp = rclcpp::Node::now();
    pcl_header.stamp = tmpStamp;
    pcl_header.frame_id = map_frame;

    //pcl_conversions::toPCL(pcl_header, mapActivePoint->header);  

    double x, y;
    PointType p;

    for(unsigned int j = yMinIndex; j < yMaxIndex; ++j)
    {
        for(unsigned int i = xMinIndex; i < xMaxIndex; ++i)
        {
            if (map_.getCost(i, j) == 100)
            {
                map_.mapToWorld(i, j, x, y);
                p.x = x;
                p.y = y;
                mapActivePoint->push_back(p);
            }
        }
    }

    // Downsample map active points
    mapDownsample_.setInputCloud(mapActivePoint);
    mapDownsample_.filter(*mapActivePointDownSample);
    //==================================================================================
     
    // Convert map active points to scan-like data in map frame  (without transformations)
    // Virtual params of 2D scan-like (zero is in Ox of the robot)
    const float angleMax = 170.0*M_PI/180.0;
    const float angleMin = -170.0*M_PI/180.0;
    const float angleIncremental = 0.1*M_PI/180.0;  //0.1
    const long int scanDataLength = (long int)((angleMax-angleMin)/angleIncremental);
    auto virtualScan = new PointType[scanDataLength];
    PointType * virPtr;
    virPtr = virtualScan;

    long int pTotal = mapActivePointDownSample->points.size();
    //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "Point %ld Downsample %ld",mapActivePoint->points.size(), pTotal);
    for(long int i = 0; i < pTotal; ++i)
    {
        PointType pTmp = mapActivePointDownSample->points.at(i);
        //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "Map Point %f %f", pTmp.x, pTmp.y);

        // Calculate the distance from map point to the robot position
        double range_ = sqrt((pTmp.x -  x_now) *(pTmp.x - x_now) + (pTmp.y - y_now)*(pTmp.y - y_now));
        // Calculate the angle (to the Ox of map frame) of vector made by map point and robot origin (map point is the head of the vector)
        double tmpAngle = atan2(pTmp.y - y_now, pTmp.x -  x_now);  
        double angle_ = tmpAngle - theta_now;       // This angle is between tmpVector and Oxr of the robot, theta_now is between Oxr and Ox of map frame
        // Normalize angle_ in the Oxr of the robot
        if (angle_ > M_PI)
        {
            angle_ -= 2*M_PI;
        }
        else if(angle_ < -M_PI)
        {
            angle_ += 2*M_PI;
        }
        
        if (range_ > virtualMax || range_ < virtualMin)
        {
            continue;
        }
        if (angle_ < angleMin || angle_ > angleMax)
        {
            continue;
        }
        // Update the closest point in this index
        long int index_, neighborExpand, expandMinIndex, expandMaxIndex, tmpIndex; 
        index_ = (long int)((angle_ - angleMin)/angleIncremental);
        // Remind: map active points and robot position are both in map frame. prevRange is distance from map point to robot position
        double prevRange = 0;
        //if (abs((*(virPtr + index_))).x > 0.01 || abs((*(virPtr + index_)).y) > 0.01)
        if ((*(virPtr + index_)).x != 0 || (*(virPtr + index_)).y != 0)
        {
            prevRange = sqrt(((*(virPtr + index_)).x - x_now)*((*(virPtr + index_)).x - x_now) + ((*(virPtr + index_)).y - y_now)*((*(virPtr + index_)).y - y_now));
        }
        
        //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "Point %f %f %f", (*(virPtr + index_)).x, (*(virPtr + index_)).y, prevRange);

        neighborExpand = (long int)((std::asin(downSampleSize/range_)/angleIncremental)/2.0);  // since updates are based on current points -> use their ranges
        expandMinIndex = std::max((long int)0, index_ - neighborExpand);
        expandMaxIndex = std::min(scanDataLength, index_ + neighborExpand);
        //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "Neighbor check %ld %ld %ld %f",neighborExpand,expandMinIndex,expandMaxIndex, range_);
        if (neighborExpand < 0)
        {
            // neighborExpand must be always bigger than 0;
            return;
        }
        
        if (prevRange < 0.01 || prevRange > range_)
        {
            tmpIndex = expandMinIndex;
            while(tmpIndex < expandMaxIndex)
            {
                /////////////////////////// Must update neighbors with different values. (CHECK LATER ...)
                // Now, all neighbors have same position -> same filter (not downsampling since number of points is not reduced, just remove behind points)
                (*(virPtr + tmpIndex)).x = pTmp.x;
                (*(virPtr + tmpIndex)).y = pTmp.y;
                ++tmpIndex;
            }  
        }
    } 

    //==================================================================================
    // Add map active points to correct type and publish
    for(long int i = 0 ; i < scanDataLength; ++i)
    {
        double checkRange = sqrt((*(virPtr + i)).x*(*(virPtr + i)).x + (*(virPtr + i)).y*(*(virPtr + i)).y);
        if (checkRange < 0.001)
        {
            continue;
        }
        PointType addTmp;
        addTmp.x = (*(virPtr + i)).x;
        addTmp.y = (*(virPtr + i)).y;
        mapActivePointICP->push_back(addTmp);
    } 

    // Publish map active ICP points
    //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "map active point frame %s", mapActivePointICP->header.frame_id.c_str());
    //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "map active point numbers %ld", mapActivePointICP->points.size());
    //pcl_conversions::toPCL(pcl_header, mapActivePointICP->header);  // publish in the map frame
    sensor_msgs::msg::PointCloud2 pubMsg;         
    pcl::toROSMsg(*mapActivePointICP, pubMsg);
    pubMsg.header = pcl_header;
    mapActivePointPub->publish(pubMsg);

    partialMapExtracted = true;
}

// Subscribe 2D scan data 
void LocalizationServer::scanCallback(const sensor_msgs::msg::LaserScan &msg)
{
    //std::lock_guard<std::recursive_mutex> cfl(mutex_);
    //RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "HAIZZZ .... %s", msg.header.frame_id.c_str());
    if (mapUpdate)
    {
        // Re-initialize the map
        mapSub.reset();
        rclcpp::QoS qosLatching = rclcpp::QoS(rclcpp::KeepLast(1));
        qosLatching.transient_local();
        qosLatching.reliable();
        mapSub = this->create_subscription<nav_msgs::msg::OccupancyGrid>(mapTopic, qosLatching, std::bind(&LocalizationServer::mapCallback, this, _1));
    }

    if (!mapReceived || !partialMapExtracted)
    {
        return;
    }

    if (mapActivePointICP->points.size() < 1)
    {
        RCLCPP_INFO(rclcpp::get_logger("ICP: Scan Callback"), "Check topic /feed_vel publication or the conversion of the partial map");
        RCLCPP_INFO(rclcpp::get_logger("ICP: Scan Callback"), "Partial Map Converted: %s",partialMapExtracted ? "true":"false");
        RCLCPP_INFO(rclcpp::get_logger("ICP: Scan Callback"), "Map active num points: %ld",mapActivePointICP->points.size()); 
        return;
    }

    /*currentTime = rclcpp::Node::now();
    if ((currentTime - lastScanTime).seconds() < scanTime)
    {
        return;
    }
    lastScanTime = currentTime;*/

    // Convert scan to point
    sensor_msgs::msg::PointCloud2 cloudMsgScanF;
    
    if(cloudScanF)
    {
        cloudScanF->clear();
    }
    else
    {
        cloudScanF = std::make_shared<PointCloud>();
    }

    double rangeCutoff = 48; //6.0;                       //===================== TEMPORARILY USED 6.0 (shorter than the range of virtual 2D scan)
    laserProjector.projectLaser(msg, cloudMsgScanF, rangeCutoff);
    pcl::fromROSMsg(cloudMsgScanF, *cloudScanF);

    //Downsampling
    scanDownsample_.setInputCloud(cloudScanF);
    scanDownsample_.filter(*cloudScanF);

    scanReceived = true;
}

//Scan matching between 2D scan and the virtual scan (from partial map), using ICP
void LocalizationServer::icpLocalizationExecution()
{
    if (!mapReceived || !partialMapExtracted || !scanReceived)
    {
        return;
    }

    if (mapActivePointICP->points.size() < 1)
    {
        RCLCPP_INFO(rclcpp::get_logger("ICP: Scan Callback"), "Check topic /feed_vel publication or the conversion of the partial map");
        RCLCPP_INFO(rclcpp::get_logger("ICP: Scan Callback"), "Partial Map Converted: %s",partialMapExtracted ? "true":"false");
        RCLCPP_INFO(rclcpp::get_logger("ICP: Scan Callback"), "Map active num points: %ld",mapActivePointICP->points.size()); 
        return;
    }
    //extractPartialMap(predictPose);

    // Transform scan data to map frame
    geometry_msgs::msg::TransformStamped transformStamped;
    try
    {
        transformStamped = tf_buffer_->lookupTransform(map_frame,lidar_frame,tf2::TimePointZero);
    }
    catch(tf2::TransformException &ex)
    {
        RCLCPP_WARN(rclcpp::get_logger("Localization Server"), "/lidar_frame to /map transformation error ...");
        return;
    }

    // Only 2D transform
    tf2::Transform transform2D;
    tf2::Quaternion quater;
    tf2::convert(transformStamped.transform, transform2D);
    quater.setRPY(0.0, 0.0, tf2::getYaw(transform2D.getRotation()));
    transform2D.getBasis().setRotation(quater);
    transform2D.getOrigin().setZ(0.0);
    tf2::convert(transform2D, transformStamped.transform);

    PointCloud::Ptr inMapCloud(new PointCloud);
    pcl_ros::transformPointCloud(*cloudScanF, *inMapCloud, transformStamped);
    pcl_conversions::toPCL(transformStamped.header, inMapCloud->header);
    PointCloud::Ptr cloudICP = inMapCloud;
    PointCloud::Ptr mapICP = mapActivePointICP;     // mapActivePointICP is already in the map frame

    rclcpp::Time currentStamp1 {0, 0, RCL_ROS_TIME};
    currentStamp1 = rclcpp::Node::now();

    _icp.setMaxCorrespondenceDistance(maxCorrespondenceDistance);  
    _icp.setMaximumIterations(maxIteration);
    _icp.setTransformationEpsilon(0.1);
    _icp.setTransformationRotationEpsilon(0.1);   // 0.1 is ok
    _icp.setEuclideanFitnessEpsilon(1);
    _icp.setInputSource(cloudICP);  
    _icp.setInputTarget(mapICP);  
    _icp.align(*cloudICP);

    // If not filter out dynamic obstacles from aligned scan
    /*sensor_msgs::msg::PointCloud2 icpPointMsg;
    pcl::toROSMsg(*cloudICP, icpPointMsg);
    icpPointPub->publish(icpPointMsg); 
    RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "ICP Iteration ...");
    RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "ICP fitness score: (%f)", _icp.getFitnessScore()); */

    int nr1 = 0, nr2 = 0;
    int totalP = 0;
    int totalPOrigin = 0;
    double fitnessScore = 0;
    Eigen::Matrix4f transforms;

    // This way is ok, but not convenient to remove dynamic obstacles  
    /*if(_icp.hasConverged())
    {
        // Manually check the convergence quality of ICP
        PointCloud inputTransformed;
        transforms = _icp.getFinalTransformation();

        std::vector<int> nnIndices(1);
        std::vector<float> nnDists(1);
        totalP = cloudICP->points.size();
        for(int i = 0; i < totalP; ++i)
        {
            //Find its neareast neighbour in the target  ==> (CHECK PAIR DISTANCE TO REMOVE PAIRS WITH TOO BIG DISTANCE)
            _icp.getSearchMethodTarget()->nearestKSearch(cloudICP->points.at(i),1.0,nnIndices,nnDists);
            if (nnDists[0] <= maxCountMatchingDistance)
            {
                nr1++;
            }

            // Deal with occlusion (incomplete targets)
            if(nnDists[0] <= maxScoreFitnessDistance)
            {
                fitnessScore += nnDists[0];
                nr2++;
            }
        }
        fitnessScore = (fitnessScore/nr2);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("Localization Server"), "ICP has not converged ..");
        return;
    } */

    // This way is more convenient to remove dynamic obstacles
    if(_icp.hasConverged())
    {
        // Manually check the convergence quality of ICP
        PointCloud inputTransformed;
        transforms = _icp.getFinalTransformation();

        std::vector<int> nnIndices(1);
        std::vector<float> nnDists(1);
        totalPOrigin = cloudICP->points.size();
        for(PointCloud::iterator it = cloudICP->begin(); it != cloudICP->end();)
        {
            //Find its neareast neighbour in the target  ==> (CHECK PAIR DISTANCE TO REMOVE PAIRS WITH TOO BIG DISTANCE)
            _icp.getSearchMethodTarget()->nearestKSearch(*it,1.0,nnIndices,nnDists);
            if (nnDists[0] <= maxCountMatchingDistance)
            {
                nr1++;
            }

            // Deal with occlusion (incomplete targets)
            if(nnDists[0] <= maxScoreFitnessDistance)
            {
                fitnessScore += nnDists[0];
                nr2++;
            }

            // Add point indices to remove  (Only need check whether it is bigger than maxScoreFitnessDistance is enough. => else of right above if)
            if (nnDists[0] > maxCountMatchingDistance && nnDists[0] > maxScoreFitnessDistance)
            {
                it = cloudICP->erase(it);
            }
            else
            {
                ++it;
            }
                      
        }
        fitnessScore = (fitnessScore/nr2);
    }
    else
    {
        // In this case, update the lastPose by using AMCL ??????
        notRelocalized = true;
        RCLCPP_ERROR(rclcpp::get_logger("Localization Server"), "ICP has not converged ..");
        return;
    }

    totalP = cloudICP->points.size();    // totalP should be here, after removed dynamic obstacles ???
    // If filter out dynamic obstacles from aligned scan
    sensor_msgs::msg::PointCloud2 icpPointMsg;
    pcl::toROSMsg(*cloudICP, icpPointMsg);
    icpPointPub->publish(icpPointMsg); 

    rclcpp::Time currentStamp2 {0, 0, RCL_ROS_TIME};
    currentStamp2 = rclcpp::Node::now();

    RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "ICP calculation time and score fitness: (%f ms) and (%f)",(currentStamp2 - currentStamp1).seconds(),_icp.getFitnessScore());

    //Publish localization states
    localization_server_msgs::msg::LocalizationStates stateMsg;
    stateMsg.num_correspondence = nr1;
    stateMsg.num_total_point = totalP;
    stateMsg.map_ratio = 100.0*(float(nr2)/float(totalPOrigin)); // (remaining/total) [0-100%]
    stateMsg.correspondence_ratio = float(nr1)/float(totalP);
    stateMsg.fitness_score = fitnessScore;
    stateMsg.correct_transform.translation.x = transforms(0,3);
    stateMsg.correct_transform.translation.y = transforms(1,3);
    stateMsg.correct_transform.translation.z = transforms(2,3);
    stateMsg.correct_distance = std::hypot(transforms(0,3), transforms(1,3));
    tf2::Matrix3x3 m(transforms(0,0), transforms(0,1), transforms(0,2),
                    transforms(1,0), transforms(1,1), transforms(1,2),
                    transforms(2,0), transforms(2,1), transforms(2,2));
    tf2::Quaternion q; m.getRotation(q); q.normalize();
    stateMsg.correct_transform.rotation = tf2::toMsg(q);
    stateMsg.correct_angle = tf2::getYaw(q);
    stateMsg.pose_stamp = transformStamped;
    LocalizationEvaluator(stateMsg);
    localizationStatePub->publish(stateMsg);



    poseCorrection(stateMsg);   /////////////////////////////////// Should make a new thread for this ???


    partialMapExtracted = false;
}

void LocalizationServer::LocalizationEvaluator(localization_server_msgs::msg::LocalizationStates &stateMsg)
{
    //using namespace localization_server_msgs;
    // Localization lost
    if (stateMsg.correspondence_ratio < l_lost_threshold)
    {
        l_lost_count++;
        if (l_lost_count >= l_lost_count_threshold)
        {
            stateMsg.state = localization_server_msgs::msg::LocalizationStates::LOCALIZATION_LOST; 
            l_lost_count = l_lost_count_threshold;
        }
        return;
    }

    l_lost_count = 0;
    
    // Localization Delocalized
    if(abs(stateMsg.correct_angle) > l_delocalized_angle_threshold || abs(stateMsg.correct_distance) > l_delocalized_distance_threshold)
    {
        stateMsg.state = localization_server_msgs::msg::LocalizationStates::LOCALIZATION_DELOCALIZED;
        return;
    }

    // Localization quality is ok
    stateMsg.state = localization_server_msgs::msg::LocalizationStates::LOCALIZATION_OK;
}

void LocalizationServer::poseCorrection(const localization_server_msgs::msg::LocalizationStates &msg)
{
    if (!robotPoseReceived)
    {
        RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Waiting for the robot pose ...");
        return;
    }

    int stateInt = -99;
    stateInt = msg.state;

    RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Value of notRelocalized: %d",notRelocalized);
    //RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Value of state: %d",stateInt);

    if (!firstInitalPose || notRelocalized)
    {
        RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Please set the robot initial pose on Rviz ...");
        lastStamp = rclcpp::Node::now();

        if(stateInt != 1)
        {
            lastStamp = rclcpp::Node::now();
            notRelocalized = true;
            // Update lastGoodPose here by using Good AMCL POSE ???  (How to confirm the AMCL Pose is good or not ?) 
        }
        else
        {
            lastStamp = rclcpp::Node::now();
            notRelocalized = false;
        }
        return;
    }

    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Localization state: %d", stateInt);

    localizationState = msg;
    std::tuple<float, float, float, float> currentPose;
    //std::tuple<float, float, float, float> lastPose = lastGoodPose;   // NOW, lastGoodPose and lastPose are same => later, lastPose should be separated from lastGoodPose
    float distTolerance = 0.0;
    float angleTolerance = 0.0;
    float x_current, y_current, z_current, w_current;
    x_current = robotPose.pose.position.x;
    y_current = robotPose.pose.position.y;
    z_current = robotPose.pose.orientation.z;
    w_current = robotPose.pose.orientation.w;
    currentPose = std::make_tuple(x_current, y_current, z_current, w_current);
    tf2::Quaternion q;
    float x_last, y_last, z_last, w_last;
    tf2::Quaternion q_last;
    std::tie(x_last, y_last, z_last, w_last) = lastPose;

    q.setZ(z_current); q.setW(w_current);
    q_last.setZ(z_last); q_last.setW(w_last);
    distTolerance = sqrt((x_current-x_last)*(x_current-x_last) + (y_current-y_last)*(y_current-y_last));
    angleTolerance = tf2::getYaw(q) - tf2::getYaw(q_last);

    // Check error after published last pose
    // Based on the data of localizationState to get correct correct angle and distance
    if (checkAfterPub && numberOfCheck <= maxNumberOfCheck)
    {
        lastStamp = rclcpp::Node::now();
        numberOfCheck += 1;
        RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Check after published last pose: %d", numberOfCheck);
        if (numberOfCheck == 1)
        {
            return;
        }

        if (stateInt != 1)
        {
            std::tuple<float, float, float, float> correctPose;
            float x_correct, y_correct, z_correct, w_correct;
            geometry_msgs::msg::Transform correctTransform = localizationState.correct_transform;
            float correctAngle = localizationState.correct_angle;
            float translationX = correctTransform.translation.x;
            float translationY = correctTransform.translation.y;
            float currentAngle = tf2::getYaw(q_last);

            x_correct = x_last + translationX;
            y_correct = y_last + translationY;
            float correct_angle_ = currentAngle + correctAngle;
            tf2::Quaternion quat;
            quat.setRPY(0, 0, correct_angle_);
            geometry_msgs::msg::Quaternion quaternionCorrect;
            tf2::convert(quat, quaternionCorrect); 
            z_correct = quaternionCorrect.z;
            w_correct = quaternionCorrect.w;
            correctPose = std::make_tuple(x_correct, y_correct, z_correct, w_correct);
            RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Pose corrected ...");
            lastPose = correctPose;

            // Publish last initial pose
            // Should pub "correctPose" or "lastGoodPose" or "no pub" here?. 
            // If pub "correctPose", the corrected pose is not correct because the current pose of robot change timely.
            //RCLCPP_WARN(rclcpp::get_logger("Correction Value"), "delta_X : %f /t delta_Y : %f /t delta_theta : %f", translationX,translationY,correctAngle);
            //if (abs(translationX) < 0.2 && abs(translationX) > 0.05 && abs(translationY) < 0.2 && abs(translationY) > 0.05 && abs(correctAngle) < 0.18 && abs(correctAngle) > 0.09)
            /*if (abs(translationX) > 0.08 || abs(translationY) > 0.08 ||  abs(correctAngle) > 0.18)
            {
                publishLastICP(correctPose);        // This publication should be checked more
            }
            else
            {
                publishLastICP(lastGoodPose);
            }*/
            // Only publish corrected pose if the errors are in bound since the robot can be suddenly jump to far position in the case of poor data
            /*if (abs(translationX) < 0.3 && abs(translationY) < 0.3 && abs(correctAngle) < 0.18)
            {
                publishLastICP(lastGoodPose);
            }*/
            
            publishLastICP(lastGoodPose);   //=> Publish any previous good pose
            rclcpp::sleep_for(std::chrono::milliseconds(5)); 
        }

        if (numberOfCheck == maxNumberOfCheck)
        {
            checkAfterPub = false;
            numberOfCheck = 0;
            if (stateInt != 1)
            {
                notRelocalized = true;
                RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Not relocalized : %d", notRelocalized);
            }
            else
            {
                notRelocalized = false;
            }
        }
    }
    else if (distTolerance > maxDistTolerance || angleTolerance > maxAngleTolerance)
    {
        RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Tolerance exceeds threshold ...");
        if (stateInt == 1)
        {
            //============= Should save lastGoodPose here??????
            RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Localization is ok, and saving current pose ...");
            saveCurrentPose(currentPose);   // Big errors, but ICP is good => SAVE AS GOOD POSE ????
            lastGoodPose = currentPose;     
            newGoodCome = true;
            lastPose = currentPose;
            /*if (newICP)
            {
                publishLastICP(lastGoodPose);
                newICP = false;
            }*/
            
        }
        else
        {
            rclcpp::Time currentStamp {0, 0, RCL_ROS_TIME};
            currentStamp = rclcpp::Node::now();
            if ((currentStamp - lastStamp).seconds() < timeWaitToPub)  // Later, change this condition by update the pose of the robot basd on AMCL in this situation
            {
                RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Relocalization waiting ...");
                return;
            }
            RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Let publish last pose ...");
            //publishLastICP(); //======= WHY PUBLISH THE POSE WHILE LOCALIZATION QUALITY IS NOT OK ?????????
            //rclcpp::sleep_for(std::chrono::milliseconds(500));
            checkAfterPub = true;
            lastStamp = rclcpp::Node::now();   
        }
    }
    else if (stateInt == 1 && distTolerance < maxDistTolerance && angleTolerance < maxAngleTolerance)
    {
        RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Localization is good, saving current pose ...");
        saveCurrentPose(currentPose);
        lastPose = currentPose;
        lastGoodPose = currentPose;         // Save the good localization to the lastGoodPose
        newGoodCome = true;
        lastStamp = rclcpp::Node::now();    
        /*if (newICP)
        {
            publishLastICP(lastGoodPose);
            newICP = false;
        }*/
        
    }
    else if (stateInt != 1)
    {
        rclcpp::Time currentStamp {0, 0, RCL_ROS_TIME};
        currentStamp = rclcpp::Node::now();
        RCLCPP_ERROR(rclcpp::get_logger("ICP Pose Correction"), "Localization lost time: %f", (currentStamp - lastStamp).seconds());
        RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Let publish last pose ...");
        if ((currentStamp - lastStamp).seconds() < timeWaitToPub)
        {
            RCLCPP_WARN(rclcpp::get_logger("ICP Pose Correction"), "Relocalization waiting ...");
            return;
        }
        //publishLastICP();  // ======= WHY PUBLISH THE POSE WHILE LOCALIZATION QUALITY IS NOT OK ?????????
        //rclcpp::sleep_for(std::chrono::milliseconds(500));
        checkAfterPub = true;
        lastStamp = currentStamp;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(5));
}

// === Get current position of the robot (to compare the gap of the current pose and the corrected pose) ===
// In normal case, the correction value should be lower than a threshold. But, in kid-napping or jumping, limit the correction value seems not good ???
void LocalizationServer::robotPoseCallback(const geometry_msgs::msg::PoseStamped &msg)
{
    //RCLCPP_INFO(rclcpp::get_logger("Localization Server"), "Robot Pose ...");
    if (!mapReceived)
    {
        return;
    }
    robotPose = msg;
    robotPoseReceived = true;
    // The current position of the robot should not be updated to fast 
    // since it takes time to complete and save the pose correction in the case that pose errors are big
    rclcpp::sleep_for(std::chrono::milliseconds(10));  
} 

void LocalizationServer::initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped &msg)
{
    //RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Received initial pose: %s",msg.header.frame_id.c_str());
    /*firstInitalPose = true;
    YAML::Node config = YAML::LoadFile(robotPosePath);
    ofstream fout(robotPosePath);
    config["first_check"] = true;
    fout << config;
    fout.close();*/

    //RCLCPP_INFO(rclcpp::get_logger("WHYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYY"), "Received initial pose: %s",msg.header.frame_id.c_str());
    //RCLCPP_INFO(rclcpp::get_logger("WHYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYYY"), "checkAfterPub: %s",checkAfterPub ? "true":"false");
    if(notRelocalized)
    {
        lastGoodPose = std::make_tuple(msg.pose.pose.position.x,msg.pose.pose.position.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);
        newGoodCome = true;
        //notRelocalized = false; // If the ICP localization is failed, only accept the good initial pose to make stateInt = 1
        // If stateInt = 1 => notRelocalized will be set to "false"
    } 
}

void LocalizationServer::amclPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped &msg)
{
    RCLCPP_INFO(rclcpp::get_logger("Subscribed AMCL Pose"), "X: %f /t Y: %f /t Z: %f /t W: %f", msg.pose.pose.position.x, 
    msg.pose.pose.position.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);
    if(notRelocalized && msg.pose.covariance[35] > 0.7)
    {
        lastGoodPose = std::make_tuple(msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w);
        newGoodCome = true;
        if(msg.pose.covariance[35] > 0.9){
            notRelocalized = false; // If the ICP localization is failed, only accept the good initial pose to make stateInt = 1
        }
        // If stateInt = 1 => notRelocalized will be set to "false"
        saveCurrentPose(lastGoodPose);
    }

    if(msg.pose.covariance[35] < 0.7){
        pub2AMCLInitial = true;
    }
    else{
        pub2AMCLInitial = false;
    }
}

void LocalizationServer::publishLastICP(std::tuple<float, float, float, float> pubPose)
{
    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Publishing initial pose for AMCL...");
    geometry_msgs::msg::PoseWithCovarianceStamped lastPoseMsg;
    float x, y, z, w;
    std::tie(x, y, z, w) = pubPose;

    /*YAML::Node config = YAML::LoadFile(robotPosePath);
    x = config["last_pose"]["x"].as<float>();
    y = config["last_pose"]["y"].as<float>();
    z = config["last_pose"]["z"].as<float>();
    w = config["last_pose"]["w"].as<float>(); */

    lastPoseMsg.header.stamp = rclcpp::Node::now();
    lastPoseMsg.header.frame_id = "map";
    lastPoseMsg.pose.pose.position.x = x;
    lastPoseMsg.pose.pose.position.y = y;
    lastPoseMsg.pose.pose.orientation.z = z;
    lastPoseMsg.pose.pose.orientation.w = w;
    if(pub2AMCLInitial){
        lastInitalPosePub->publish(lastPoseMsg);
    }
    else{
        amclCloudCompensation->publish(lastPoseMsg);
    }
}

void LocalizationServer::saveCurrentPose(const std::tuple<float, float, float, float> &currentPose)
{
    RCLCPP_INFO(rclcpp::get_logger("ICP Pose Correction"), "Saving current pose ...");
    float x, y, z, w;
    std::tie(x, y, z, w) = currentPose;
    YAML::Node config = YAML::LoadFile(robotPosePath);
    ofstream fout(robotPosePath);
    config["last_pose"]["x"] = x;
    config["last_pose"]["y"] = y;
    config["last_pose"]["z"] = z;
    config["last_pose"]["w"] = w;
    fout << config;
    fout.close();
}

std::tuple<float, float, float, float> LocalizationServer::getLastPose()
{
    float x, y, z, w;
    YAML::Node config = YAML::LoadFile(robotPosePath);
    x = config["last_pose"]["x"].as<float>();
    y = config["last_pose"]["y"].as<float>();
    z = config["last_pose"]["z"].as<float>();
    w = config["last_pose"]["w"].as<float>();
    return std::make_tuple(x, y, z, w);
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LocalizationServer>());
    rclcpp::shutdown();
    return 0;
}
