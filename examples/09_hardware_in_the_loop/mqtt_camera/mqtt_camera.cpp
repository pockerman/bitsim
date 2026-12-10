//
// Created by alex on 11/22/25.
//

#include "bitsim/bitsim_config.h"

#ifdef BITSIM_MQTT

#include "bitsim/network/messages.h"
#include "bitsim/network/mqtt_subscriber.h"
#include "bitsim/sensors/messages/camera.h"

#include <chrono>
#include <iostream>

int main()
{
    using namespace bitsim;

    // The frames of the camera called "camera" on the robot "odysseus"
    const auto topic = network::topic("odysseus", "camera", network::Stream::DATA);
    network::MqttSubscriber camera_subscriber("tcp://localhost:1883", topic);
    camera_subscriber.connect();
    std::cout << "Reading " << topic
              << ". Press a key in the window for the next frame, Esc to stop" << std::endl;

    network::SequenceTracker sequence;
    while (true)
    {
        const auto text = camera_subscriber.poll(std::chrono::milliseconds(3000));
        if (!text)
        {
            continue;
        }
        const auto frame = sensors::CameraMessage::parse(*text);
        if (!frame)
        {
            std::cout << "Not a camera frame: ignored" << std::endl;
            continue;
        }
        sequence.accept(frame->seq);
        std::cout << "frame " << frame->seq << " at board time " << frame->t << " s, "
                  << frame->image.cols << "x" << frame->image.rows << ", " << sequence.n_lost()
                  << " lost so far" << std::endl;

        cv::imshow("Image", frame->image);
        if (cv::waitKey(0) == 27)
        {
            break;
        }
    }
    return 0;
}

#else
#include <iostream>
int main()
{
    std::cerr << "This example requires MQTT and OpenCV to be enable. "
                 "Reconfigure bitsim with ENABLE_MQTT=ON and ENABLE_OPENCV=ON"
              << std::endl;
    return 1;
}
#endif