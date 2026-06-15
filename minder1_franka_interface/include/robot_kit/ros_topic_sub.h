#ifndef GENERIC_TOPIC_SUBSCRIBER_H
#define GENERIC_TOPIC_SUBSCRIBER_H

#include <rclcpp/rclcpp.hpp>
#include <functional>
#include <memory>
#include <map>
#include <string>
#include <mutex>
#include <vector>
#include <atomic>

/**
 * @brief 通用ROS Topic订阅器类
 * 支持订阅不同类型的消息，自动存储最新数据，线程安全
 */
class GenericTopicSubscriber {
public:
    explicit GenericTopicSubscriber(ros::NodeHandle& nh) : nh_(nh) {}

    template<typename MessageType>
    bool subscribe(const std::string& topic_name, uint32_t queue_size = 10, bool enable_snapshot = true) {
        return subscribeInternal<MessageType>(topic_name, nullptr, queue_size, enable_snapshot);
    }

    template<typename MessageType>
    bool subscribe(const std::string& topic_name,
                   std::function<void(const typename MessageType::ConstPtr&)> callback,
                   uint32_t queue_size = 10,
                   bool enable_snapshot = true) {
        return subscribeInternal<MessageType>(topic_name, callback, queue_size, enable_snapshot);
    }

    template<typename MessageType>
    size_t subscribeBatch(const std::vector<std::string>& topic_names,
                          uint32_t queue_size = 10,
                          bool enable_snapshot = true) {
        size_t success_count = 0;
        for (const auto& topic_name : topic_names) {
            if (subscribe<MessageType>(topic_name, queue_size, enable_snapshot)) {
                success_count++;
            }
        }
        return success_count;
    }

    template<typename MessageType>
    bool getData(const std::string& topic_name, typename MessageType::ConstPtr& data) {
        auto it = data_map_.find(topic_name);
        if (it == data_map_.end()) {
            ROS_WARN_THROTTLE(5.0, "Topic '%s' is not subscribed!", topic_name.c_str());
            return false;
        }

        auto mutex_it = mutex_map_.find(topic_name);
        if (mutex_it == mutex_map_.end()) {
            return false;
        }

        std::lock_guard<std::mutex> lock(*mutex_it->second);
        auto data_ptr = std::static_pointer_cast<typename MessageType::ConstPtr>(it->second);

        if (*data_ptr) {
            data = *data_ptr;
            return true;
        } else {
            ROS_WARN_THROTTLE(5.0, "No data received yet on topic: %s", topic_name.c_str());
            return false;
        }
    }

    /**
     * @brief 【修复版】获取快照数据（无锁，超快速读取）
     */
    template<typename MessageType>
    bool getSnapshot(const std::string& topic_name, MessageType& data) {
        auto it = snapshot_map_.find(topic_name);
        if (it == snapshot_map_.end()) {
            ROS_WARN_THROTTLE(5.0, "Topic '%s' has no snapshot data (maybe snapshot not enabled?)",
                             topic_name.c_str());
            return false;
        }

        // ✅ 修复：正确的类型转换
        // snapshot_map_ 存储的是 void* 指向 shared_ptr<MessageType>
        auto snapshot_holder = std::static_pointer_cast<std::shared_ptr<MessageType>>(it->second);

        // ✅ 修复：只需要一次解引用
        if (*snapshot_holder) {
            data = **snapshot_holder;  // 第一个*获取 shared_ptr<MessageType>，第二个*获取 MessageType
            return true;
        } else {
            ROS_WARN_THROTTLE(5.0, "No snapshot data received yet on topic: %s", topic_name.c_str());
            return false;
        }
    }

    template<typename MessageType>
    size_t getSnapshotBatch(const std::vector<std::string>& topic_names,
                           std::map<std::string, MessageType>& data_map) {
        size_t success_count = 0;
        data_map.clear();

        for (const auto& topic_name : topic_names) {
            MessageType data;
            if (getSnapshot<MessageType>(topic_name, data)) {
                data_map[topic_name] = data;
                success_count++;
            }
        }
        return success_count;
    }

    template<typename MessageType>
    bool getDataCopy(const std::string& topic_name, MessageType& data) {
        typename MessageType::ConstPtr data_ptr;
        if (getData<MessageType>(topic_name, data_ptr)) {
            data = *data_ptr;
            return true;
        }
        return false;
    }

    template<typename MessageType>
    size_t getDataBatch(const std::vector<std::string>& topic_names,
                        std::map<std::string, typename MessageType::ConstPtr>& data_map) {
        size_t success_count = 0;
        data_map.clear();

        for (const auto& topic_name : topic_names) {
            typename MessageType::ConstPtr data;
            if (getData<MessageType>(topic_name, data)) {
                data_map[topic_name] = data;
                success_count++;
            }
        }
        return success_count;
    }

    bool hasData(const std::string& topic_name) const {
        return data_map_.find(topic_name) != data_map_.end();
    }

    bool hasSnapshot(const std::string& topic_name) const {
        auto it = snapshot_map_.find(topic_name);
        if (it == snapshot_map_.end()) {
            return false;
        }
        // ✅ 修复：正确检查快照是否存在
        auto snapshot_holder = std::static_pointer_cast<std::shared_ptr<void>>(it->second);
        return *snapshot_holder != nullptr;
    }

    ros::Time getDataTimestamp(const std::string& topic_name) const {
        auto it = timestamp_map_.find(topic_name);
        if (it != timestamp_map_.end()) {
            return it->second;
        }
        return ros::Time(0);
    }

    bool isDataFresh(const std::string& topic_name, double max_age = 1.0) const {
        ros::Time timestamp = getDataTimestamp(topic_name);
        if (timestamp == ros::Time(0)) {
            return false;
        }
        return (ros::Time::now() - timestamp).toSec() < max_age;
    }

    bool unsubscribe(const std::string& topic_name) {
        auto it = subscribers_.find(topic_name);
        if (it != subscribers_.end()) {
            it->second.shutdown();
            subscribers_.erase(it);
            data_map_.erase(topic_name);
            mutex_map_.erase(topic_name);
            timestamp_map_.erase(topic_name);
            snapshot_map_.erase(topic_name);
            ROS_INFO("Unsubscribed from topic: %s", topic_name.c_str());
            return true;
        }
        ROS_WARN("Topic '%s' was not subscribed!", topic_name.c_str());
        return false;
    }

    void unsubscribeAll() {
        for (auto& pair : subscribers_) {
            pair.second.shutdown();
            ROS_INFO("Unsubscribed from topic: %s", pair.first.c_str());
        }
        subscribers_.clear();
        data_map_.clear();
        mutex_map_.clear();
        timestamp_map_.clear();
        snapshot_map_.clear();
    }

    bool isSubscribed(const std::string& topic_name) const {
        return subscribers_.find(topic_name) != subscribers_.end();
    }

    size_t getSubscriberCount() const {
        return subscribers_.size();
    }

    std::vector<std::string> getSubscribedTopics() const {
        std::vector<std::string> topics;
        topics.reserve(subscribers_.size());
        for (const auto& pair : subscribers_) {
            topics.push_back(pair.first);
        }
        return topics;
    }

    void printSubscriptionInfo() const {
        ROS_INFO("=== Subscription Information ===");
        ROS_INFO("Total subscribed topics: %lu", subscribers_.size());
        for (const auto& pair : subscribers_) {
            bool has_data = hasData(pair.first);
            bool has_snap = hasSnapshot(pair.first);
            ros::Time timestamp = getDataTimestamp(pair.first);
            ROS_INFO("  - %s: Data=%s Snapshot=%s (timestamp: %.3f)",
                     pair.first.c_str(),
                     has_data ? "YES" : "NO",
                     has_snap ? "YES" : "NO",
                     timestamp.toSec());
        }
        ROS_INFO("================================");
    }

    ~GenericTopicSubscriber() {
        unsubscribeAll();
    }

private:
    template<typename MessageType>
    bool subscribeInternal(const std::string& topic_name,
                          std::function<void(const typename MessageType::ConstPtr&)> callback,
                          uint32_t queue_size,
                          bool enable_snapshot) {
        if (subscribers_.find(topic_name) != subscribers_.end()) {
            ROS_WARN("Topic '%s' is already subscribed!", topic_name.c_str());
            return false;
        }

        auto data_ptr = std::make_shared<typename MessageType::ConstPtr>();
        auto mutex_ptr = std::make_shared<std::mutex>();

        // ✅ 修复：创建正确的快照存储结构
        std::shared_ptr<std::shared_ptr<MessageType>> snapshot_ptr;
        if (enable_snapshot) {
            snapshot_ptr = std::make_shared<std::shared_ptr<MessageType>>(nullptr);
        }

        ros::Subscriber sub = nh_.subscribe<MessageType>(
            topic_name,
            queue_size,
            [this, data_ptr, mutex_ptr, callback, topic_name, snapshot_ptr, enable_snapshot]
            (const typename MessageType::ConstPtr& msg) {
                // 存储原始数据和时间戳
                {
                    std::lock_guard<std::mutex> lock(*mutex_ptr);
                    *data_ptr = msg;
                    timestamp_map_[topic_name] = ros::Time::now();
                }

                // ✅ 修复：正确更新快照
                if (enable_snapshot && snapshot_ptr) {
                    // 创建消息的深拷贝
                    *snapshot_ptr = std::make_shared<MessageType>(*msg);
                }

                if (callback) {
                    callback(msg);
                }
            }
        );

        if (sub) {
            subscribers_[topic_name] = sub;
            data_map_[topic_name] = std::static_pointer_cast<void>(data_ptr);
            mutex_map_[topic_name] = mutex_ptr;
            timestamp_map_[topic_name] = ros::Time(0);

            if (enable_snapshot) {
                snapshot_map_[topic_name] = std::static_pointer_cast<void>(snapshot_ptr);
            }

            ROS_INFO("Successfully subscribed to topic: %s (snapshot: %s)",
                     topic_name.c_str(), enable_snapshot ? "enabled" : "disabled");
            return true;
        } else {
            ROS_ERROR("Failed to subscribe to topic: %s", topic_name.c_str());
            return false;
        }
    }

    ros::NodeHandle& nh_;
    std::map<std::string, ros::Subscriber> subscribers_;
    std::map<std::string, std::shared_ptr<void>> data_map_;
    std::map<std::string, std::shared_ptr<std::mutex>> mutex_map_;
    mutable std::map<std::string, ros::Time> timestamp_map_;
    std::map<std::string, std::shared_ptr<void>> snapshot_map_;
};

#endif // GENERIC_TOPIC_SUBSCRIBER_H