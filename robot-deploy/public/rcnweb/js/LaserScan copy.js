/*
 * @Author: Mr_Yao 2316718372@qq.com
 * @Date: 2022-03-30 12:12:02
 * @LastEditors: Mr_Yao 2316718372@qq.com
 * @LastEditTime: 2025-03-20 14:39:28
 * @FilePath: /casterwebdemo-v0.0.1-bab7a6/webtest/LaserScan.js
 * @Description: 雷达绘制类，优化后在tf位置更新时进行绘制
 */

/**
 * 雷达扫描类，用于绘制雷达扫描结果
 * @param options - 配置项
 * @param options.ros - ROS连接实例
 * @param options.topic - 雷达数据话题，默认为"/scan"
 * @param options.rate - 更新频率，默认为10Hz
 * @param options.strokeSize - 雷达线宽，默认为1
 * @param options.strokeColor - 雷达线颜色，默认为红色
 */
var LaserScan = function (options) {
  var that = this;
  options = options || {};
  this.ros = options.ros;
  this.topic = options.topic || "/scan";
  this.rate = options.rate || 10;
  this.strokeSize = options.strokeSize || 1;
  this.strokeColor = options.strokeColor || createjs.Graphics.getRGB(200, 0, 0);

  // 创建绘图对象
  this.graphics = new createjs.Graphics();
  // 创建形状对象
  createjs.Shape.call(this, this.graphics);

  // 存储点位信息
  this.points = [];

  // 订阅雷达数据话题
  this.rosTopic = new ROSLIB.Topic({
    ros: this.ros,
    name: this.topic,
    messageType: "sensor_msgs/LaserScan",
  });

  this.lastUpdateTime = 0;

  var that = this;
  this.rosTopic.subscribe(function (message) {
    var currentTime = new Date().getTime();
    if (currentTime - that.lastUpdateTime < 1000 / that.rate) {
      return;
    }

    that.lastUpdateTime = currentTime;

    // 清除之前的绘图
    that.graphics.clear();

    // 设置线宽和颜色
    that.graphics.setStrokeStyle(that.strokeSize, 0, 0, 10, true);
    that.graphics.beginStroke(that.strokeColor);

    let range_min = message.range_min;
    let range_max = message.range_max;
    let angle = message.angle_min;
    let angle_increment = message.angle_increment;

    // 存储点位信息
    that.points = [];

    for (let i = 0; i < message.ranges.length; i++, angle += angle_increment) {
      let range = message.ranges[i];
      if (range < range_min || range > range_max) {
        continue;
      }

      let x = (range * Math.cos(angle)) / that.scaleX;
      let y = (-range * Math.sin(angle)) / that.scaleY;

      // 存储点位信息
      that.points.push({ x: x, y: y });
    }

    that.graphics.endStroke();
  });
};

// 继承createjs.Shape
LaserScan.prototype = Object.create(createjs.Shape.prototype);
LaserScan.prototype.constructor = LaserScan;

/**
 * 设置变换矩阵，更新雷达位置和方向
 * @param x - x坐标
 * @param y - y坐标
 * @param scaleX - x轴缩放比例
 * @param scaleY - y轴缩放比例
 * @param rotation - 旋转角度
 */
LaserScan.prototype.setTransform = function (x, y, scaleX, scaleY, rotation) {
  // 更新缩放比例
  this.scaleX = scaleX;
  this.scaleY = scaleY;

  // 更新位置和旋转
  this.x = x;
  this.y = y;
  this.rotation = rotation;

  // 绘制雷达扫描线
  this.drawLaserScan();
};

/**
 * 绘制雷达扫描线
 */
LaserScan.prototype.drawLaserScan = function () {
  if (this.points.length === 0) return;

  this.graphics.clear();
  this.graphics.setStrokeStyle(this.strokeSize, 0, 0, 10, true);
  this.graphics.beginStroke(this.strokeColor);

  for (let i = 0; i < this.points.length; i++) {
    let point = this.points[i];
    this.graphics.moveTo(0, 0);
    this.graphics.lineTo(point.x, point.y);
  }

  this.graphics.endStroke();
};
