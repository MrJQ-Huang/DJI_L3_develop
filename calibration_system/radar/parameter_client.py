"""Short-lived ROS parameter client; never blocks the GUI event thread."""
import argparse
import json
import sys
import time

from .filter_parameters import FILTER_PARAMETER_NAMES, validate_filter_parameters
from .filter_store import filter_settings_path, save_filter_parameters


def transact(call, operation, values=None, *, save=None):
    """Keep atomic-set/readback/reacquire ordering testable without ROS."""
    if operation == "apply":
        values = validate_filter_parameters(values)
        result = call("set", values)
        if not result["successful"]:
            raise RuntimeError(result["reason"] or "节点拒绝参数")
    current = validate_filter_parameters(call("get", list(FILTER_PARAMETER_NAMES)))
    result = {"ok": True, "parameters": current, "reacquired": False, "saved": False}
    if operation == "apply":
        if current != values:
            result.update(ok=False, error="节点回读值与提交值不一致，请重新读取")
            return result
        try:
            response = call("reacquire", None)
            result.update(ok=response["successful"], reacquired=response["successful"])
            if not response["successful"]:
                result["error"] = response["reason"] or "清除跟踪锁定失败"
        except Exception as exc:
            result.update(ok=False, error=str(exc))
        if result["ok"] and save is not None:
            try:
                save(current)
                result["saved"] = True
            except Exception as exc:
                result.update(ok=False, error=f"参数已应用，但保存失败；重启仍使用原配置：{exc}")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("read", "apply"))
    parser.add_argument("--values", default="null")
    parser.add_argument("--settings-file", default=str(filter_settings_path()))
    args = parser.parse_args(argv)
    node = None
    try:
        import rclpy
        from rclpy.parameter import Parameter, parameter_value_to_python
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically
        from std_srvs.srv import Trigger

        rclpy.init()
        node = rclpy.create_node("agps_corner_parameter_client")
        deadline = time.monotonic() + 8.0

        def call(operation, data):
            if operation == "get":
                service = GetParameters
                path = "/corner_reflector_detector/get_parameters"
                request = service.Request(names=data)
            elif operation == "set":
                service = SetParametersAtomically
                path = "/corner_reflector_detector/set_parameters_atomically"
                request = service.Request(parameters=[
                    Parameter(name, value=value).to_parameter_msg() for name, value in data.items()])
            else:
                service = Trigger
                path = "/radar/calibration/reacquire"
                request = service.Request()
            client = node.create_client(service, path)
            try:
                remaining = max(0.0, deadline - time.monotonic())
                if not client.wait_for_service(timeout_sec=remaining):
                    raise RuntimeError(f"服务不可用：{path}")
                future = client.call_async(request)
                rclpy.spin_until_future_complete(
                    node, future, timeout_sec=max(0.0, deadline - time.monotonic()))
                if not future.done():
                    raise RuntimeError(f"服务响应超时：{path}")
                response = future.result()
                if operation == "get":
                    return {name: parameter_value_to_python(value)
                            for name, value in zip(data, response.values)}
                if operation == "set":
                    return dict(successful=response.result.successful, reason=response.result.reason)
                return dict(successful=response.success, reason=response.message)
            finally:
                node.destroy_client(client)

        result = transact(call, args.operation, json.loads(args.values),
                          save=lambda values: save_filter_parameters(args.settings_file, values))
        if result["saved"]:
            result["settings_file"] = args.settings_file
    except Exception as exc:
        result = {"ok": False, "error": str(exc)}
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(result, ensure_ascii=False), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
