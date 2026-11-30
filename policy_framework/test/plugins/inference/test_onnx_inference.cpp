// Copyright 2026 PAL Robotics S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "policy_framework/plugins/inference/onnx_inference.hpp"
#include "rclcpp/rclcpp.hpp"

using policy_framework::OnnxInference;
using policy_framework::PluginContext;

namespace
{

PluginContext make_context(const std::string & model_path)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"policy.model_path", model_path}});
  return {std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_onnx", opts), "policy"};
}

const std::string kModel = std::string(TEST_MODELS_DIR) + "/affine.onnx";

}  // namespace

TEST(OnnxInference, ExposesMetadataAndStaticShapes)
{
  OnnxInference inf;
  inf.configure(make_context(kModel));
  const auto & m = inf.model();
  EXPECT_EQ(m.metadata.at("joint_names"), "a,b");
  // Dynamic batch dimension is fixed to 1.
  EXPECT_EQ(m.inputs.at("obs").shape, (std::vector<int64_t>{1, 3}));
  EXPECT_EQ(m.inputs.at("obs").data.size(), 3u);
  EXPECT_EQ(m.inputs.at("time_step").shape, (std::vector<int64_t>{1, 1}));
  EXPECT_EQ(m.outputs.at("actions").shape, (std::vector<int64_t>{1, 2}));
  EXPECT_EQ(m.outputs.at("echo").data.size(), 1u);
}

TEST(OnnxInference, RunWritesOutputsInPlace)
{
  OnnxInference inf;
  inf.configure(make_context(kModel));
  auto in = inf.model().inputs;
  auto out = inf.model().outputs;
  in["obs"].data = {1.0F, 2.0F, 3.0F};
  in["time_step"].data = {7.0F};
  const float * actions_ptr = out["actions"].data.data();

  ASSERT_TRUE(inf.run(in, out));
  // [1,2,3] @ [[1,0],[0,2],[1,1]] + [0.5,-0.5] = [4.5, 6.5]
  EXPECT_FLOAT_EQ(out["actions"].data[0], 4.5F);
  EXPECT_FLOAT_EQ(out["actions"].data[1], 6.5F);
  EXPECT_FLOAT_EQ(out["echo"].data[0], 7.0F);
  EXPECT_EQ(out["actions"].data.data(), actions_ptr);  // no reallocation

  in["obs"].data = {0.0F, 0.0F, 0.0F};
  ASSERT_TRUE(inf.run(in, out));
  EXPECT_FLOAT_EQ(out["actions"].data[0], 0.5F);
}

TEST(OnnxInference, RejectsANonPositiveThreadCount)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"p.model_path", kModel}, {"p.num_threads", 0}});
  policy_framework::OnnxInference inf;
  EXPECT_ANY_THROW(
    inf.configure({std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_onnx_threads", opts),
        "p"}));
}

TEST(OnnxInference, WarmStartRunsOnceInConfigureAndKeepsTheModelZeroed)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"p.model_path", kModel}, {"p.warm_start", true}});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_onnx_warm", opts);
  OnnxInference inf;
  inf.configure({node, "p"});
  EXPECT_TRUE(node->get_parameter("p.warm_start").as_bool());
  // The warm-up runs on copies: the model description keeps its zeroed templates.
  for (const auto & [name, t] : inf.model().outputs) {
    for (float v : t.data) {EXPECT_EQ(v, 0.0F) << name;}
  }
  // A real step after the warm-up binds the caller's buffers and computes normally.
  auto in = inf.model().inputs;
  auto out = inf.model().outputs;
  in["obs"].data = {1.0F, 2.0F, 3.0F};
  in["time_step"].data = {7.0F};
  ASSERT_TRUE(inf.run(in, out));
  EXPECT_FLOAT_EQ(out["actions"].data[0], 4.5F);
  EXPECT_FLOAT_EQ(out["actions"].data[1], 6.5F);
  EXPECT_FLOAT_EQ(out["echo"].data[0], 7.0F);
}

PluginContext make_context(
  const std::string & node_name, const std::vector<rclcpp::Parameter> & extra)
{
  rclcpp::NodeOptions opts;
  std::vector<rclcpp::Parameter> params{{"p.model_path", kModel}};
  params.insert(params.end(), extra.begin(), extra.end());
  opts.parameter_overrides(params);
  return {std::make_shared<rclcpp_lifecycle::LifecycleNode>(node_name, opts), "p"};
}

TEST(OnnxInference, RejectsAnUnknownExecutionProvider)
{
  OnnxInference inf;
  EXPECT_ANY_THROW(inf.configure(make_context("test_onnx_ep", {{"p.execution_provider", "tpu"}})));
}

TEST(OnnxInference, RejectsAnOpenVinoDeviceThatIsNotPresent)
{
  OnnxInference inf;
  EXPECT_ANY_THROW(
    inf.configure(
      make_context(
        "test_onnx_ov_dev",
        {{"p.execution_provider", "openvino"}, {"p.openvino_device", "NO_SUCH_DEVICE"}})));
}

TEST(OnnxInference, RunsOnOpenVinoCpu)
{
#ifndef ONNXRUNTIME_EP_OPENVINO_LIBRARY
  GTEST_SKIP() << "Built without onnxruntime_ep_openvino_vendor";
#endif
  // The CPU EP fallback is disabled on this path, so this only passes on OpenVINO itself.
  OnnxInference inf;
  inf.configure(make_context("test_onnx_ov_cpu", {{"p.execution_provider", "openvino"}}));
  auto in = inf.model().inputs;
  auto out = inf.model().outputs;
  in["obs"].data = {1.0F, 2.0F, 3.0F};
  in["time_step"].data = {7.0F};
  ASSERT_TRUE(inf.run(in, out));
  EXPECT_FLOAT_EQ(out["actions"].data[0], 4.5F);
  EXPECT_FLOAT_EQ(out["actions"].data[1], 6.5F);
}

TEST(OnnxInference, PassesOpenVinoConfigToThePlugin)
{
#ifndef ONNXRUNTIME_EP_OPENVINO_LIBRARY
  GTEST_SKIP() << "Built without onnxruntime_ep_openvino_vendor";
#endif
  // Malformed JSON only fails if the config actually reaches OpenVINO's load_config parser.
  OnnxInference bad;
  EXPECT_ANY_THROW(
    bad.configure(
      make_context(
        "test_onnx_ov_bad_cfg",
        {{"p.execution_provider", "openvino"}, {"p.openvino_config", "{not json"}})));

  OnnxInference good;
  good.configure(
    make_context(
      "test_onnx_ov_cfg",
      {{"p.execution_provider", "openvino"},
        {"p.openvino_config",
          R"({"CPU": {"PERFORMANCE_HINT": "LATENCY", "NUM_STREAMS": "1",)"
          R"( "INFERENCE_NUM_THREADS": "1", "INFERENCE_PRECISION_HINT": "f32"}})"}}));
  auto in = good.model().inputs;
  auto out = good.model().outputs;
  in["obs"].data = {1.0F, 2.0F, 3.0F};
  ASSERT_TRUE(good.run(in, out));
  EXPECT_FLOAT_EQ(out["actions"].data[0], 4.5F);
}

TEST(OnnxInference, ModelPathCanBeADirectory)
{
  OnnxInference inf;
  inf.configure(make_context(TEST_MODELS_DIR));
  EXPECT_EQ(inf.model().outputs.size(), 2u);
}

TEST(OnnxInference, MissingModelThrows)
{
  OnnxInference inf;
  EXPECT_ANY_THROW(inf.configure(make_context("/nonexistent/model.onnx")));
  EXPECT_ANY_THROW(inf.configure(make_context("")));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
