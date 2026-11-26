/**
 * StabilizedLaserScan - 带TF滤波的激光扫描可视化
 * 解决TF抖动导致的雷达点云抖动问题
 *
 * 主要特性：
 * 1. TF滑动窗口滤波
 * 2. 指数平滑滤波
 * 3. 分离雷达数据和TF变换处理
 * 4. 高性能BufferGeometry渲染
 */

/**
 * @constructor
 * @param options - object with following keys:
 *  * ros - the ROSLIB.Ros connection handle
 *  * topic - the laser scan topic to listen to (default: '/scan')
 *  * tfClient - the TF client handle to use
 *  * frameID - the frame ID of the laser scan (default: 'base_scan')
 *  * color - (optional) color of the points (default 0x00FF00)
 *  * pointSize - (optional) size to draw each point (default 0.03)
 *  * useTfFiltering - (optional) whether to use TF filtering (default true)
 *  * filterWindowSize - (optional) sliding window size for filtering (default 5)
 *  * smoothingFactor - (optional) exponential smoothing factor (default 0.3)
 */
ROS3D.StabilizedLaserScan = function (options) {
  // Set prototype first before calling initObject3D
  if (!ROS3D.StabilizedLaserScan.prototype._initialized) {
    ROS3D.StabilizedLaserScan.prototype = Object.create(
      THREE.Object3D.prototype
    );
    ROS3D.StabilizedLaserScan.prototype.constructor = ROS3D.StabilizedLaserScan;
    ROS3D.StabilizedLaserScan.prototype._initialized = true;
  }
  Object.setPrototypeOf(this, ROS3D.StabilizedLaserScan.prototype);
  ROS3D.initObject3D(this);

  options = options || {};
  this.ros = options.ros;
  this.topicName = options.topic || "/scan";
  this.tfClient = options.tfClient;
  this.frameID = options.frameID || "base_scan";
  this.color = options.color || 0x00ff00;
  this.pointSize = options.pointSize || 0.03;

  // 滤波参数
  this.useTfFiltering = options.useTfFiltering !== false;
  this.filterWindowSize = options.filterWindowSize || 5; // 滑动窗口大小
  this.smoothingFactor = options.smoothingFactor || 0.3; // 指数平滑系数

  // TF快照模式：为每帧数据绑定其采集时刻的TF（更彻底解决抖动）
  this.useTfSnapshot = options.useTfSnapshot !== false; // 默认启用快照模式

  // 状态变量
  this.lastScanMessage = null;
  this.relativePoints = []; // 雷达局部坐标
  this.tfHistory = []; // TF历史记录（用于滤波模式）
  this.filteredTransform = null;
  this.lastTransformTime = 0;

  // TF快照缓存（方案C）
  this.tfCache = new Map(); // timestamp -> transform
  this.lockedTransform = null; // 当前帧锁定的TF
  this.latestTFFromClient = null; // TFClient提供的最新TF（用于快照模式）
  this.latestTFTimestamp = null; // 最新TF的时间戳
  this.tfCacheMaxSize = 100; // 缓存最大大小
  this.tfCacheMaxAge = 1.0; // 缓存最大年龄（秒）

  // 可视化 - Call via prototype to ensure method is available
  ROS3D.StabilizedLaserScan.prototype.initVisualization.call(this);
  // Call subscribe via prototype to ensure method is available
  ROS3D.StabilizedLaserScan.prototype.subscribe.call(this);

  console.log(
    "StabilizedLaserScan initialized - TF filtering:",
    this.useTfFiltering,
    "TF snapshot:",
    this.useTfSnapshot
  );
};

// Prototype is now set in constructor, but keep this for backward compatibility
if (!ROS3D.StabilizedLaserScan.prototype._initialized) {
  ROS3D.StabilizedLaserScan.prototype = Object.create(THREE.Object3D.prototype);
  ROS3D.StabilizedLaserScan.prototype.constructor = ROS3D.StabilizedLaserScan;
  ROS3D.StabilizedLaserScan.prototype._initialized = true;
}

ROS3D.StabilizedLaserScan.prototype.initVisualization = function () {
  // 使用BufferGeometry（新版本THREE.js）
  this.geometry = new THREE.BufferGeometry();
  this.maxPoints = 360;

  // 预分配顶点和颜色
  var positions = new Float32Array(this.maxPoints * 3);
  var colors = new Float32Array(this.maxPoints * 3);
  var color = new THREE.Color(this.color);

  for (var i = 0; i < this.maxPoints; i++) {
    // 位置初始化为 (0, 0, 0)
    positions[i * 3] = 0;
    positions[i * 3 + 1] = 0;
    positions[i * 3 + 2] = 0;
    // 颜色
    colors[i * 3] = color.r;
    colors[i * 3 + 1] = color.g;
    colors[i * 3 + 2] = color.b;
  }

  this.geometry.setAttribute(
    "position",
    new THREE.BufferAttribute(positions, 3)
  );
  this.geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));

  // 材质（使用PointsMaterial）
  this.material = new THREE.PointsMaterial({
    size: this.pointSize,
    vertexColors: true,
    transparent: true,
    opacity: 0.8,
    depthTest: true, // 启用深度测试，避免无效点显示
    depthWrite: true,
    sizeAttenuation: true, // 点的大小随距离衰减，避免远处点过大
    alphaTest: 0.1, // 丢弃透明度低于0.1的片段，避免无效点显示
  });

  // 使用Points（新版本THREE.js）
  this.points = new THREE.Points(this.geometry, this.material);
  this.add(this.points);

  // 保存对 attributes 的引用以便后续更新
  this.positionAttribute = this.geometry.attributes.position;
  this.colorAttribute = this.geometry.attributes.color;
};

ROS3D.StabilizedLaserScan.prototype.subscribe = function () {
  // 订阅雷达数据
  this.scanTopic = new ROSLIB.Topic({
    ros: this.ros,
    name: this.topicName,
    messageType: "sensor_msgs/LaserScan",
  });

  // Use prototype method to ensure it's available
  var processScanMethod = ROS3D.StabilizedLaserScan.prototype.processScan;
  if (processScanMethod) {
    this.scanTopic.subscribe(processScanMethod.bind(this));
  } else {
    // Fallback: use this.processScan if available
    this.scanTopic.subscribe(
      this.processScan ? this.processScan.bind(this) : function () {}
    );
  }

  // 如果需要，设置TF监听
  if (this.tfClient) {
    if (this.useTfSnapshot) {
      // 方案C：订阅TF话题缓存TF数据
      var setupTFCacheMethod = ROS3D.StabilizedLaserScan.prototype.setupTFCache;
      if (setupTFCacheMethod) {
        setupTFCacheMethod.call(this);
      }
    } else {
      // 方案A：持续监听TF更新（滤波模式）
      var setupTFListenerMethod =
        ROS3D.StabilizedLaserScan.prototype.setupTFListener;
      if (setupTFListenerMethod) {
        setupTFListenerMethod.call(this);
      }
    }
  }
};

ROS3D.StabilizedLaserScan.prototype.unsubscribe = function () {
  if (this.scanTopic) {
    this.scanTopic.unsubscribe();
  }

  // 取消TF订阅
  if (this.tfClient && this.tfUpdate) {
    try {
      if (this.tfClient.unsubscribe) {
        this.tfClient.unsubscribe(this.frameID, this.tfUpdate);
      }
    } catch (e) {
      console.warn("TF unsubscribe failed:", e);
    }
  }

  // 取消TF缓存订阅
  if (this.tfCacheTopic) {
    this.tfCacheTopic.unsubscribe();
  }
};

/**
 * 方案C：设置TF缓存（订阅TF话题并缓存）
 */
ROS3D.StabilizedLaserScan.prototype.setupTFCache = function () {
  // 订阅TF话题来缓存TF数据
  try {
    this.tfCacheTopic = new ROSLIB.Topic({
      ros: this.ros,
      name: "/tf",
      messageType: "tf2_msgs/TFMessage",
    });

    this.tfCacheTopic.subscribe(this.cacheTF.bind(this));
    console.log("TF cache subscribed for snapshot mode");
  } catch (e) {
    console.warn("TF cache subscription failed:", e);
  }

  // 同时监听TFClient的更新来补充缓存（作为备用）
  if (this.tfClient) {
    this.tfUpdate = function (transformMsg) {
      // 保存TFClient提供的最新TF（用于快照模式）
      var currentTime = Date.now() / 1000.0;
      this.latestTFFromClient = transformMsg;
      this.latestTFTimestamp = currentTime;

      // 将TFClient的更新也加入缓存（使用当前时间戳）
      this.tfCache.set(currentTime, {
        transform: transformMsg,
        timestamp: currentTime,
        childFrame: this.frameID,
        parentFrame: this.tfClient.fixedFrame || "map",
      });

      // 限制缓存大小
      if (this.tfCache.size > this.tfCacheMaxSize) {
        var firstKey = this.tfCache.keys().next().value;
        this.tfCache.delete(firstKey);
      }

      // 调试信息（减少频率）
      if (this.tfCache.size % 50 === 0) {
        console.log("TF cache size:", this.tfCache.size, "latest TF updated");
      }
    }.bind(this);

    try {
      this.tfClient.subscribe(this.frameID, this.tfUpdate);
      console.log("TFClient also subscribed for cache backup");
    } catch (e) {
      console.warn("TFClient subscription for cache failed:", e);
    }
  }
};

/**
 * 缓存TF数据
 */
ROS3D.StabilizedLaserScan.prototype.cacheTF = function (tfMsg) {
  if (!tfMsg || !tfMsg.transforms) {
    console.warn("Invalid TF message format");
    return;
  }

  var fixedFrame = this.tfClient ? this.tfClient.fixedFrame : "map";
  var cachedCount = 0;

  // 缓存所有相关的TF变换
  for (var i = 0; i < tfMsg.transforms.length; i++) {
    var t = tfMsg.transforms[i];

    // 只缓存与当前frameID相关的TF
    if (
      t.child_frame_id === this.frameID ||
      t.header.frame_id === this.frameID
    ) {
      // 使用时间戳作为key
      var getTimestampMethod = ROS3D.StabilizedLaserScan.prototype.getTimestamp;
      var timestamp = getTimestampMethod
        ? getTimestampMethod.call(this, t.header.stamp)
        : this.getTimestamp
        ? this.getTimestamp(t.header.stamp)
        : null;
      var key = timestamp;

      // 存储变换
      this.tfCache.set(key, {
        transform: t.transform,
        timestamp: timestamp,
        childFrame: t.child_frame_id,
        parentFrame: t.header.frame_id,
      });

      cachedCount++;

      // 限制缓存大小
      if (this.tfCache.size > this.tfCacheMaxSize) {
        // 删除最旧的条目
        var firstKey = this.tfCache.keys().next().value;
        this.tfCache.delete(firstKey);
      }
    }
  }

  // 调试信息
  if (cachedCount > 0) {
    console.log(
      "Cached",
      cachedCount,
      "TF transforms, total cache size:",
      this.tfCache.size
    );
  }

  // 清理过期缓存
  this.cleanupTFCache();
};

/**
 * 获取时间戳（秒）
 */
ROS3D.StabilizedLaserScan.prototype.getTimestamp = function (stamp) {
  if (typeof stamp === "object" && stamp.secs !== undefined) {
    return stamp.secs + stamp.nsecs * 1e-9;
  }
  return Date.now() / 1000.0;
};

/**
 * 清理过期的TF缓存
 */
ROS3D.StabilizedLaserScan.prototype.cleanupTFCache = function () {
  var currentTime = Date.now() / 1000.0;
  var keysToDelete = [];

  this.tfCache.forEach(
    function (value, key) {
      if (currentTime - value.timestamp > this.tfCacheMaxAge) {
        keysToDelete.push(key);
      }
    }.bind(this)
  );

  keysToDelete.forEach(
    function (key) {
      this.tfCache.delete(key);
    }.bind(this)
  );
};

/**
 * 方案A：设置TF监听（持续更新模式，用于滤波）
 */
ROS3D.StabilizedLaserScan.prototype.setupTFListener = function () {
  // 监听TF变换
  this.tfUpdate = function (transformMsg) {
    this.processTF(transformMsg);
  }.bind(this);

  // 订阅TF（TFClient.subscribe只接受frameID和回调函数）
  // fixedFrame是在创建TFClient时设置的
  try {
    this.tfClient.subscribe(this.frameID, this.tfUpdate);
    console.log("TF listener subscribed for frame:", this.frameID);
  } catch (e) {
    console.warn("TF subscription failed:", e);
    // 如果订阅失败，尝试延迟重试
    var that = this;
    setTimeout(function () {
      try {
        that.tfClient.subscribe(that.frameID, that.tfUpdate);
        console.log("TF listener subscribed (retry) for frame:", that.frameID);
      } catch (e2) {
        console.error("TF subscription retry failed:", e2);
      }
    }, 500);
  }
};

ROS3D.StabilizedLaserScan.prototype.processScan = function (message) {
  // 保存原始雷达数据
  this.lastScanMessage = message;

  // 更新frameID（如果消息中的frame_id与设置的不同）
  if (message.header && message.header.frame_id) {
    this.frameID = message.header.frame_id;
  }

  // 计算局部坐标点 - use prototype method to ensure it's available
  var calculateRelativePointsMethod =
    ROS3D.StabilizedLaserScan.prototype.calculateRelativePoints;
  if (calculateRelativePointsMethod) {
    calculateRelativePointsMethod.call(this, message);
  } else if (this.calculateRelativePoints) {
    this.calculateRelativePoints(message);
  }

  // 根据模式选择TF处理方式
  if (this.useTfSnapshot) {
    // 方案C：查找并锁定对应时间戳的TF
    var processScanWithSnapshotMethod =
      ROS3D.StabilizedLaserScan.prototype.processScanWithSnapshot;
    if (processScanWithSnapshotMethod) {
      processScanWithSnapshotMethod.call(this, message);
    } else if (this.processScanWithSnapshot) {
      this.processScanWithSnapshot(message);
    }
  } else {
    // 方案A：使用滤波后的TF变换
    if (this.filteredTransform) {
      var applyTransformMethod =
        ROS3D.StabilizedLaserScan.prototype.applyTransform;
      if (applyTransformMethod) {
        applyTransformMethod.call(this, this.filteredTransform);
      } else if (this.applyTransform) {
        this.applyTransform(this.filteredTransform);
      }
    } else {
      var applyLocalPointsMethod =
        ROS3D.StabilizedLaserScan.prototype.applyLocalPoints;
      if (applyLocalPointsMethod) {
        applyLocalPointsMethod.call(this);
      } else if (this.applyLocalPoints) {
        this.applyLocalPoints();
      }
    }
  }
};

/**
 * 方案C：处理扫描数据并使用TF快照
 * 改进：优先使用雷达数据时间戳对应的TF，而不是"最新"的TF
 * 这样可以减少旋转时的错位
 */
ROS3D.StabilizedLaserScan.prototype.processScanWithSnapshot = function (
  message
) {
  var scanTimestamp = null;

  // 获取雷达数据的时间戳
  if (message.header && message.header.stamp) {
    var getTimestampMethod = ROS3D.StabilizedLaserScan.prototype.getTimestamp;
    if (getTimestampMethod) {
      scanTimestamp = getTimestampMethod.call(this, message.header.stamp);
    } else if (this.getTimestamp) {
      scanTimestamp = this.getTimestamp(message.header.stamp);
    }
  }

  // 如果有时间戳，优先查找最接近时间戳的TF
  if (scanTimestamp !== null && this.tfCache.size > 0) {
    // 查找最接近的TF（优先使用时间戳匹配）
    var bestTransform = null;
    var minTimeDiff = Infinity;
    var timeTolerance = 0.05; // 50ms容差（更严格，提高精度）

    // 第一轮：优先选择时间戳在雷达数据之前的TF（更准确）
    this.tfCache.forEach(function (value, key) {
      var timeDiff = scanTimestamp - key; // 正数表示TF在雷达数据之前
      if (timeDiff >= 0 && timeDiff < minTimeDiff && timeDiff < timeTolerance) {
        minTimeDiff = timeDiff;
        bestTransform = value.transform;
      }
    });

    // 第二轮：如果没找到之前的TF，查找最接近的（放宽条件）
    if (!bestTransform) {
      minTimeDiff = Infinity;
      this.tfCache.forEach(function (value, key) {
        var timeDiff = Math.abs(key - scanTimestamp);
        if (timeDiff < minTimeDiff && timeDiff < 0.1) {
          // 放宽到100ms
          minTimeDiff = timeDiff;
          bestTransform = value.transform;
        }
      });
    }

    var applyTransformMethod =
      ROS3D.StabilizedLaserScan.prototype.applyTransform;
    var applyLocalPointsMethod =
      ROS3D.StabilizedLaserScan.prototype.applyLocalPoints;

    if (bestTransform) {
      // 找到匹配的TF，锁定并使用
      this.lockedTransform = bestTransform;
      if (applyTransformMethod) {
        applyTransformMethod.call(this, bestTransform);
      } else if (this.applyTransform) {
        this.applyTransform(bestTransform);
      }
      return;
    }

    // 如果时间戳匹配失败，使用最接近的TF（放宽条件）
    var closestTransform = null;
    var closestTimeDiff = Infinity;

    this.tfCache.forEach(function (value, key) {
      var timeDiff = Math.abs(key - scanTimestamp);
      if (timeDiff < closestTimeDiff) {
        closestTimeDiff = timeDiff;
        closestTransform = value.transform;
      }
    });

    if (closestTransform && closestTimeDiff < 0.2) {
      // 如果时间差在200ms内，使用最接近的TF
      this.lockedTransform = closestTransform;
      if (applyTransformMethod) {
        applyTransformMethod.call(this, closestTransform);
      } else if (this.applyTransform) {
        this.applyTransform(closestTransform);
      }
      return;
    }
  }

  // 如果没有时间戳或找不到匹配的TF，使用最新的TF（回退方案）
  var applyTransformMethod = ROS3D.StabilizedLaserScan.prototype.applyTransform;
  var applyLocalPointsMethod =
    ROS3D.StabilizedLaserScan.prototype.applyLocalPoints;

  if (this.latestTFFromClient) {
    this.lockedTransform = this.latestTFFromClient;
    if (applyTransformMethod) {
      applyTransformMethod.call(this, this.latestTFFromClient);
    } else if (this.applyTransform) {
      this.applyTransform(this.latestTFFromClient);
    }
    return;
  }

  // 如果缓存中有数据，使用最新的TF
  if (this.tfCache.size > 0) {
    var latestKey = Array.from(this.tfCache.keys()).sort().pop();
    var latestTF = this.tfCache.get(latestKey);
    if (latestTF) {
      this.lockedTransform = latestTF.transform;
      if (applyTransformMethod) {
        applyTransformMethod.call(this, latestTF.transform);
      } else if (this.applyTransform) {
        this.applyTransform(latestTF.transform);
      }
      return;
    }
  }

  // 最后回退：使用局部坐标
  if (applyLocalPointsMethod) {
    applyLocalPointsMethod.call(this);
  } else if (this.applyLocalPoints) {
    this.applyLocalPoints();
  }
};

ROS3D.StabilizedLaserScan.prototype.calculateRelativePoints = function (
  message
) {
  var ranges = message.ranges;
  var numPoints = Math.min(ranges.length, this.maxPoints);

  // 如果点数变化，重新分配顶点
  if (numPoints > this.maxPoints) {
    var oldMax = this.maxPoints;
    this.maxPoints = numPoints;
    // 重新创建 BufferGeometry attributes
    var positions = new Float32Array(this.maxPoints * 3);
    var colors = new Float32Array(this.maxPoints * 3);
    var color = new THREE.Color(this.color);

    // 复制旧数据
    if (this.positionAttribute) {
      var oldPositions = this.positionAttribute.array;
      for (var i = 0; i < oldMax * 3; i++) {
        positions[i] = oldPositions[i];
      }
    }
    if (this.colorAttribute) {
      var oldColors = this.colorAttribute.array;
      for (var i = 0; i < oldMax * 3; i++) {
        colors[i] = oldColors[i];
      }
    }

    // 初始化新顶点
    for (var i = oldMax; i < this.maxPoints; i++) {
      positions[i * 3] = 0;
      positions[i * 3 + 1] = 0;
      positions[i * 3 + 2] = 0;
      colors[i * 3] = color.r;
      colors[i * 3 + 1] = color.g;
      colors[i * 3 + 2] = color.b;
    }

    this.geometry.setAttribute(
      "position",
      new THREE.BufferAttribute(positions, 3)
    );
    this.geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    this.positionAttribute = this.geometry.attributes.position;
    this.colorAttribute = this.geometry.attributes.color;
  }

  this.relativePoints = [];

  for (var i = 0; i < numPoints; i++) {
    var range = ranges[i];

    // 检查有效性
    if (
      range === null ||
      range === undefined ||
      range < message.range_min ||
      range > message.range_max ||
      !isFinite(range)
    ) {
      this.relativePoints.push(new THREE.Vector3(0, 0, 0));
      continue;
    }

    // 计算局部坐标
    var angle = message.angle_min + i * message.angle_increment;
    var x = range * Math.cos(angle);
    var y = range * Math.sin(angle);
    var z = 0;

    this.relativePoints.push(new THREE.Vector3(x, y, z));
  }
};

ROS3D.StabilizedLaserScan.prototype.processTF = function (transformMsg) {
  if (!this.useTfFiltering) {
    // 如果不使用滤波，直接应用变换
    this.filteredTransform = transformMsg;
    if (this.lastScanMessage && this.relativePoints.length > 0) {
      var calculateRelativePointsMethod =
        ROS3D.StabilizedLaserScan.prototype.calculateRelativePoints;
      var applyTransformMethod =
        ROS3D.StabilizedLaserScan.prototype.applyTransform;
      if (calculateRelativePointsMethod) {
        calculateRelativePointsMethod.call(this, this.lastScanMessage);
      } else if (this.calculateRelativePoints) {
        this.calculateRelativePoints(this.lastScanMessage);
      }
      if (applyTransformMethod) {
        applyTransformMethod.call(this, this.filteredTransform);
      } else if (this.applyTransform) {
        this.applyTransform(this.filteredTransform);
      }
    }
    return;
  }

  var currentTime = Date.now();

  // 添加时间戳检查，避免过于频繁的更新
  if (currentTime - this.lastTransformTime < 16) {
    // ~60fps
    return;
  }

  this.lastTransformTime = currentTime;

  // 保存到历史记录
  this.tfHistory.push({
    transform: transformMsg,
    timestamp: currentTime,
  });

  // 保持历史记录大小
  if (this.tfHistory.length > this.filterWindowSize * 2) {
    this.tfHistory = this.tfHistory.slice(-this.filterWindowSize);
  }

  // 应用滤波
  this.applyTFFiltering();

  // 如果有雷达数据，重新应用变换
  if (this.lastScanMessage && this.relativePoints.length > 0) {
    var calculateRelativePointsMethod =
      ROS3D.StabilizedLaserScan.prototype.calculateRelativePoints;
    var applyTransformMethod =
      ROS3D.StabilizedLaserScan.prototype.applyTransform;
    if (calculateRelativePointsMethod) {
      calculateRelativePointsMethod.call(this, this.lastScanMessage);
    } else if (this.calculateRelativePoints) {
      this.calculateRelativePoints(this.lastScanMessage);
    }
    if (applyTransformMethod) {
      applyTransformMethod.call(this, this.filteredTransform);
    } else if (this.applyTransform) {
      this.applyTransform(this.filteredTransform);
    }
  }
};

ROS3D.StabilizedLaserScan.prototype.applyTFFiltering = function () {
  if (this.tfHistory.length === 0) return;

  // 方法1：移动平均（简单有效）
  if (this.tfHistory.length >= this.filterWindowSize) {
    var recentTransforms = this.tfHistory.slice(-this.filterWindowSize);
    this.filteredTransform = this.calculateMovingAverage(recentTransforms);
  }

  // 方法2：指数平滑（适用于实时场景）
  else if (this.filteredTransform) {
    var latestTransform = this.tfHistory[this.tfHistory.length - 1].transform;
    this.filteredTransform = this.applyExponentialSmoothing(
      this.filteredTransform,
      latestTransform,
      this.smoothingFactor
    );
  }

  // 第一次收到TF
  else {
    this.filteredTransform =
      this.tfHistory[this.tfHistory.length - 1].transform;
  }
};

ROS3D.StabilizedLaserScan.prototype.calculateMovingAverage = function (
  transforms
) {
  // 对位置和旋转分别求平均
  var avgTranslation = new THREE.Vector3(0, 0, 0);
  var avgRotation = new THREE.Quaternion();

  var weightSum = 0;

  // 加权平均（最近的数据权重更高）
  for (var i = 0; i < transforms.length; i++) {
    var weight = (i + 1) / transforms.length; // 线性权重
    var tf = transforms[i].transform;

    // 累加位置
    var translation = new THREE.Vector3(
      tf.translation.x,
      tf.translation.y,
      tf.translation.z
    );

    avgTranslation.add(translation.multiplyScalar(weight));

    // 累加旋转（使用SLERP）
    var rotation = new THREE.Quaternion(
      tf.rotation.x,
      tf.rotation.y,
      tf.rotation.z,
      tf.rotation.w
    );

    // 对于四元数，需要特殊处理平均
    if (i === 0) {
      avgRotation.copy(rotation);
    } else {
      // 使用球面线性插值
      avgRotation.slerp(rotation, weight / (weightSum + weight));
    }

    weightSum += weight;
  }

  // 归一化
  avgTranslation.divideScalar(weightSum);
  avgRotation.normalize();

  // 创建平均后的变换
  return {
    translation: {
      x: avgTranslation.x,
      y: avgTranslation.y,
      z: avgTranslation.z,
    },
    rotation: {
      x: avgRotation.x,
      y: avgRotation.y,
      z: avgRotation.z,
      w: avgRotation.w,
    },
  };
};

ROS3D.StabilizedLaserScan.prototype.applyExponentialSmoothing = function (
  oldTf,
  newTf,
  alpha
) {
  // 指数平滑：filtered = alpha * new + (1-alpha) * old

  var oldPos = new THREE.Vector3(
    oldTf.translation.x,
    oldTf.translation.y,
    oldTf.translation.z
  );
  var newPos = new THREE.Vector3(
    newTf.translation.x,
    newTf.translation.y,
    newTf.translation.z
  );

  // 位置平滑（使用兼容的lerp方法）
  var smoothedPos = oldPos.clone().lerp(newPos, alpha);

  // 旋转平滑（使用SLERP，兼容旧版THREE.js）
  var oldRot = new THREE.Quaternion(
    oldTf.rotation.x,
    oldTf.rotation.y,
    oldTf.rotation.z,
    oldTf.rotation.w
  );
  var newRot = new THREE.Quaternion(
    newTf.rotation.x,
    newTf.rotation.y,
    newTf.rotation.z,
    newTf.rotation.w
  );

  // 使用slerp方法（兼容旧版THREE.js）
  var smoothedRot = oldRot.clone().slerp(newRot, alpha);

  return {
    translation: {
      x: smoothedPos.x,
      y: smoothedPos.y,
      z: smoothedPos.z,
    },
    rotation: {
      x: smoothedRot.x,
      y: smoothedRot.y,
      z: smoothedRot.z,
      w: smoothedRot.w,
    },
  };
};

ROS3D.StabilizedLaserScan.prototype.applyTransform = function (transform) {
  if (!transform || this.relativePoints.length === 0) return;

  // 创建变换矩阵
  var translation = new THREE.Vector3(
    transform.translation.x,
    transform.translation.y,
    transform.translation.z
  );

  var rotation = new THREE.Quaternion(
    transform.rotation.x,
    transform.rotation.y,
    transform.rotation.z,
    transform.rotation.w
  );

  var scale = new THREE.Vector3(1, 1, 1);

  var matrix = new THREE.Matrix4();
  matrix.compose(translation, rotation, scale);

  // 应用变换到所有点（使用Geometry API）
  var baseColor = new THREE.Color(this.color);
  var numPoints = Math.min(this.relativePoints.length, this.maxPoints);

  for (var i = 0; i < numPoints; i++) {
    var point = this.relativePoints[i];

    if (point && point.length() > 0.001) {
      // 有效点
      var transformedPoint = point.clone().applyMatrix4(matrix);
      this.positionAttribute.setXYZ(
        i,
        transformedPoint.x,
        transformedPoint.y,
        transformedPoint.z
      );
      this.colorAttribute.setXYZ(i, baseColor.r, baseColor.g, baseColor.b);
    } else {
      // 隐藏无效点（移到很远的地方，并设置为黑色）
      this.positionAttribute.setXYZ(i, 0, 0, -1000);
      this.colorAttribute.setXYZ(i, 0, 0, 0);
    }
  }

  // 隐藏未使用的点
  for (var i = numPoints; i < this.maxPoints; i++) {
    this.positionAttribute.setXYZ(i, 0, 0, -1000);
    this.colorAttribute.setXYZ(i, 0, 0, 0);
  }

  // 标记需要更新
  this.positionAttribute.needsUpdate = true;
  this.colorAttribute.needsUpdate = true;
};

ROS3D.StabilizedLaserScan.prototype.applyLocalPoints = function () {
  // 当没有TF时，直接显示局部坐标点
  var baseColor = new THREE.Color(this.color);
  var numPoints = Math.min(this.relativePoints.length, this.maxPoints);

  for (var i = 0; i < numPoints; i++) {
    var point = this.relativePoints[i];

    if (point && point.length() > 0.001) {
      this.positionAttribute.setXYZ(i, point.x, point.y, point.z);
      this.colorAttribute.setXYZ(i, baseColor.r, baseColor.g, baseColor.b);
    } else {
      // 隐藏无效点（移到很远的地方）
      this.positionAttribute.setXYZ(i, 0, 0, -1000);
      this.colorAttribute.setXYZ(i, 0, 0, 0);
    }
  }

  // 隐藏未使用的点
  for (var i = numPoints; i < this.maxPoints; i++) {
    this.positionAttribute.setXYZ(i, 0, 0, -1000);
    this.colorAttribute.setXYZ(i, 0, 0, 0);
  }

  this.positionAttribute.needsUpdate = true;
  this.colorAttribute.needsUpdate = true;
};

// 添加到ROS3D命名空间
if (typeof ROS3D !== "undefined") {
  ROS3D.StabilizedLaserScan = ROS3D.StabilizedLaserScan;
}

// 导出模块（如果使用模块系统）
if (typeof module !== "undefined" && module.exports) {
  module.exports = ROS3D.StabilizedLaserScan;
}
