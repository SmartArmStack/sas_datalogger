/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_datalogger.
#
#    sas_datalogger is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_datalogger is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_datalogger.  If not, see <https://www.gnu.org/licenses/>.
*/

/**
 * @file test_datalogger_client.cpp
 * @brief Tests of the messages that the client sends for each type of value.
 */

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <sas_datalogger/sas_datalogger_client.hpp>

using sas_msgs::msg::LogDatum;
using Values = std::vector<double>;
using Layout = std::vector<int>;

class DataloggerClientTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    const rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("test_datalogger_client");
    sas::DataloggerClient client_{node_};
    const Eigen::MatrixXd matrix_ = (Eigen::MatrixXd(3, 4) << 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12).finished();

    /// Log the value until it is received.
    template <typename T>
    LogDatum logged(const T& value)
    {
        const std::string name = ::testing::UnitTest::GetInstance()->current_test_info()->name();
        LogDatum::ConstSharedPtr received;
        const auto subscription = node_->create_subscription<LogDatum>("/sas_datalogger/log", 100,
                                                                       [&](const LogDatum::ConstSharedPtr& msg)
                                                                       {
                                                                           if (msg->name == name)
                                                                               received = msg;
                                                                       });
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
        while (!received && std::chrono::steady_clock::now() < deadline)
        {
            client_.log(name, value);
            rclcpp::spin_some(node_);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_TRUE(received) << "Nothing was received";
        return received ? *received : LogDatum();
    }
};

TEST_F(DataloggerClientTest, IsEnabledWhenSomeoneListens)
{
    EXPECT_FALSE(client_.is_enabled());
    const auto subscription =
        node_->create_subscription<LogDatum>("/sas_datalogger/log", 100, [](const LogDatum::ConstSharedPtr&) {});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (!client_.is_enabled() && std::chrono::steady_clock::now() < deadline)
    {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_TRUE(client_.is_enabled());
    EXPECT_FALSE(client_.is_enabled(2));
}

TEST_F(DataloggerClientTest, MatrixIsSentColumnByColumn)
{
    const auto msg = logged(matrix_);
    EXPECT_EQ(msg.layout, (Layout{3, 4}));
    EXPECT_EQ(msg.value, (Values{1, 5, 9, 2, 6, 10, 3, 7, 11, 4, 8, 12}));
}

TEST_F(DataloggerClientTest, PartOfAMatrixHasOnlyItsOwnValues)
{
    const auto msg = logged(matrix_.block(1, 1, 2, 3));
    EXPECT_EQ(msg.layout, (Layout{2, 3}));
    EXPECT_EQ(msg.value, (Values{6, 10, 7, 11, 8, 12}));
}

TEST_F(DataloggerClientTest, RowOfAMatrix)
{
    const auto msg = logged(matrix_.row(1));
    EXPECT_EQ(msg.layout, (Layout{1, 4}));
    EXPECT_EQ(msg.value, (Values{5, 6, 7, 8}));
}

TEST_F(DataloggerClientTest, Vector)
{
    const auto msg = logged(Eigen::VectorXd(matrix_.col(1)));
    EXPECT_EQ(msg.layout, (Layout{3, 1}));
    EXPECT_EQ(msg.value, (Values{2, 6, 10}));
}

TEST_F(DataloggerClientTest, StandardVector)
{
    const auto msg = logged(Values{1, 2, 3});
    EXPECT_TRUE(msg.layout.empty());
    EXPECT_EQ(msg.value, (Values{1, 2, 3}));
}

TEST_F(DataloggerClientTest, Number)
{
    const auto msg = logged(5);
    EXPECT_TRUE(msg.layout.empty());
    EXPECT_EQ(msg.value, (Values{5}));
}

TEST_F(DataloggerClientTest, Text)
{
    const auto msg = logged("hello");
    EXPECT_TRUE(msg.value.empty());
    EXPECT_EQ(msg.strvalue, "hello");
}
