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

#ifndef POLICY_FRAMEWORK__PLUGINS__INFERENCE__ONNX_INFERENCE_HPP_
#define POLICY_FRAMEWORK__PLUGINS__INFERENCE__ONNX_INFERENCE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "policy_framework/plugin_interfaces.hpp"

namespace policy_framework
{

/**
 * @brief Inference stage running an ONNX model with ONNX Runtime (CPU EP, or the OpenVINO EP).
 *
 * Parameters (under `<policy>.`):
 * - `model_path` (string, required): `.onnx` file, or a directory whose first `.onnx` file (in
 *   lexicographic order) is used.
 * - `num_threads` (int, default 1): ONNX Runtime intra-op threads. 1 keeps the timing
 *   deterministic. OpenVINO ignores it: set INFERENCE_NUM_THREADS in `openvino_config`.
 * - `execution_provider` (string, default `cpu`): `cpu`, or `openvino` for the OpenVINO EP plugin
 *   of onnxruntime_ep_openvino_vendor, registered process-wide on first use. The CPU EP fallback
 *   is disabled on that path, so a model OpenVINO cannot fully run fails at configure.
 * - `openvino_device` (string, default `CPU`): OpenVINO device with `openvino`, as the plugin
 *   names it: CPU, GPU, NPU, or GPU.0, GPU.1 when OpenCL exposes several GPUs.
 * - `openvino_config` (string, default empty): OpenVINO properties as JSON per device, passed to
 *   the plugin's `load_config`, e.g. `{"CPU": {"INFERENCE_NUM_THREADS": "1"}}`. Malformed JSON
 *   fails at configure. The key must be `openvino_device` exactly (`GPU.0`, not `GPU`): OpenVINO
 *   silently ignores properties under another key.
 * - `warm_start` (bool, default false): run the model once on zeroed inputs in configure(), so
 *   the first control step does not show ONNX Runtime's one-off initialisation peak.
 *
 * All inputs/outputs must be float32. Dynamic dimensions are fixed to 1 (batch of one).
 * The ONNX `metadata_props` are exposed as ModelInfo::metadata.
 *
 * run() binds ONNX Runtime directly to the caller's tensor buffers (no copies). The bindings
 * are cached and only rebuilt when the caller passes different buffers.
 */
class OnnxInference : public Inference
{
public:
  OnnxInference();
  ~OnnxInference() override;

  /// @throws std::runtime_error when the model cannot be found/loaded or is not float32, or
  ///   with `openvino` when the plugin was not built in or the device is not present, or
  ///   when the `warm_start` inference fails.
  void configure(const PluginContext & ctx) override;
  const ModelInfo & model() const override {return model_;}
  bool run(const TensorMap & inputs, TensorMap & outputs) override;

  /**
   * @brief Resolve a model path that may be a directory.
   * @throws std::runtime_error when nothing usable is found.
   */
  static std::string resolve_model_path(const std::string & path);

private:
  // ONNX Runtime stays out of this header, so that users of the class do not need it.
  struct Impl;
  std::unique_ptr<Impl> impl_;
  ModelInfo model_;
  rclcpp::Logger logger_{rclcpp::get_logger("OnnxInference")};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__PLUGINS__INFERENCE__ONNX_INFERENCE_HPP_
