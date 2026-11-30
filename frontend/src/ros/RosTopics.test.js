import assert from 'node:assert/strict'
import test from 'node:test'
import {
  configureTopicSubscriptionQos,
  ROS_TOPICS,
} from './RosTopics.js'

test('tf_static requests retained reliable transforms from rosbridge', () => {
  assert.equal(ROS_TOPICS.tfStatic.subscriptionQueueLength, 100)
  const messages = []
  const topic = {
    callForSubscribeAndAdvertise: (message) => messages.push(message),
  }
  const qos = ROS_TOPICS.tfStatic.subscriptionQos
  configureTopicSubscriptionQos(topic, qos)
  topic.callForSubscribeAndAdvertise({
    op: 'subscribe',
    topic: ROS_TOPICS.tfStatic.name,
    type: ROS_TOPICS.tfStatic.messageType,
  })

  assert.deepEqual(messages, [{
    op: 'subscribe',
    topic: '/tf_static',
    type: 'tf2_msgs/msg/TFMessage',
    qos: {
      history: 'keep_last',
      depth: 100,
      reliability: 'reliable',
      durability: 'transient_local',
    },
  }])
})
