import 'dart:convert';

import 'package:bson/bson.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:get/get.dart';
import 'package:open_mower_app/controllers/robot_state_controller.dart';
import 'package:open_mower_app/controllers/sensors_controller.dart';
import 'package:open_mower_app/controllers/settings_controller.dart';
import 'package:open_mower_app/io/mqtt_connection.dart';

import 'classic_flutter_samples.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  late RobotStateController robot;
  late SensorsController sensors;
  late MqttConnection mqtt;

  setUpAll(() {
    Get.testMode = true;
    Get.put(SettingsController());
    robot = Get.put(RobotStateController());
    sensors = Get.put(SensorsController());
    mqtt = MqttConnection();
  });

  tearDownAll(Get.reset);

  Map<String, dynamic> sample(String topic) {
    final bytes = base64Decode(mqttSamples[topic]!);
    return BsonCodec.deserialize(BsonBinary.from(bytes));
  }

  group('ROS 2 gateway samples in the classic Flutter app', () {
    test('only advertises enabled actions', () {
      mqtt.parseActionInfos(sample('actions/bson'));

      expect(robot.hasAction('mower_logic:idle/start_mowing'), isTrue);
      expect(robot.hasAction('mower_logic/reset_emergency'), isFalse);
    });

    test('distinguishes open and closed map overlays', () {
      mqtt.parseMapOverlay(sample('map_overlay/bson'));

      final open = robot.mapOverlay.value.polygons.first;
      final closed = robot.mapOverlay.value.polygons.last;
      expect(robot.mapOverlay.value.polygons, hasLength(2));
      expect(open.isClosed, isFalse);
      expect(open.overlay.computeMetrics().single.isClosed, isFalse);
      expect(closed.isClosed, isTrue);
      expect(closed.overlay.computeMetrics().single.isClosed, isTrue);
      expect(open.lineWidth, closeTo(0.06, 1e-9));
      expect(closed.lineWidth, 1.0);
      expect(open.overlay.getBounds(), closed.overlay.getBounds());
      expect(closed.color, 'green');
    });

    test('reads saved integer geometry and docking pose', () {
      final packet = sample('map/bson');
      mqtt.parseMap(packet);

      expect(packet['d']['areas'][0]['properties']['custom']['x'], isA<int>());
      expect(packet['d']['docking_stations'][0]['properties']['serial'], 42);
      final map = robot.map.value;
      expect(map.mowingAreas, hasLength(1));
      expect(map.mowingAreas.single.computeMetrics().single.isClosed, isTrue);
      expect(map.width, 5.0);
      expect(map.height, 5.0);
      expect(map.dockX, 1.0);
      expect(map.dockY, -2.0);
      expect(map.dockHeading, 0.0);
    });

    test('reads sensor metadata and the live blade speed', () {
      mqtt.parseSensorInfos(sample('sensor_infos/bson'));
      mqtt.parseSensorData(
        'om_mow_motor_rpm',
        sample('sensors/om_mow_motor_rpm/bson'),
      );

      final rpm = sensors.sensorStates['om_mow_motor_rpm'];
      expect(rpm, isNotNull);
      expect(rpm!.unit, 'rpm');
      expect(rpm.hasMinMax, isFalse);
      expect(rpm.value, 100.0);
      mqtt.parseSensorData('om_v_charge', sample('sensors/om_v_charge/bson'));
      expect(sensors.sensorStates['om_v_charge']!.unit, 'V');
      expect(sensors.sensorStates['om_v_charge']!.value, 31.5);
      expect(sensors.sensorStates['om_left_esc_temp']!.unit, 'deg.C');
    });

    test('reads a fresh robot state', () {
      mqtt.parseRobotState(sample('robot_state/bson'));

      final state = robot.robotState.value;
      expect(state.isConnected, isTrue);
      expect(state.currentState, 'IDLE');
      expect(state.batteryPercent, 0.75);
      expect(state.gpsPercent, 1.0);
      expect(state.isCharging, isTrue);
      expect(state.rainDetected, isTrue);
      expect(state.isEmergency, isFalse);
      expect(state.headingValid, isTrue);
      expect(state.posX, 2.0);
      expect(state.posY, -4.0);
    });
  });
}
