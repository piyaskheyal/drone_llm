#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from openai import OpenAI
import json

SYSTEM_PROMPT = """You are a drone flight controller assistant.
The user gives you a natural language flight command.
You must respond with ONLY a valid JSON object and nothing else.
No explanation, no markdown, no extra text — just raw JSON.

Available actions and their exact schema:

{"action": "takeoff", "params": {"altitude": <float, meters>}}

Examples:
User: "take off to 5 meters"
{"action": "takeoff", "params": {"altitude": 5.0}}

User: "lift off to 10m"
{"action": "takeoff", "params": {"altitude": 10.0}}

User: "go up to 3 meters"
{"action": "takeoff", "params": {"altitude": 3.0}}

If the command is not a supported action, respond with:
{"action": "unknown", "params": {}}
"""

class LLMCommander(Node):
    def __init__(self):
        super().__init__('llm_commander')

        self.command_pub = self.create_publisher(String, '/drone/command', 10)

        # Point openai client to LM Studio local server
        self.client = OpenAI(
            base_url="http://localhost:1234/v1",
            api_key="not-needed"  # LM Studio doesn't require a real key
        )

        self.get_logger().info('LLM Commander ready. Type a flight command:')
        self.run_loop()

    def query_llm(self, user_input: str) -> dict:
        try:
            response = self.client.chat.completions.create(
                model="local-model",  # LM Studio ignores this, uses loaded model
                messages=[
                    {"role": "system", "content": SYSTEM_PROMPT},
                    {"role": "user",   "content": user_input}
                ],
                temperature=0.0,   # zero temp = deterministic, no hallucination
                max_tokens=100
            )
            raw = response.choices[0].message.content.strip()
            self.get_logger().info(f'LLM raw response: {raw}')
            return json.loads(raw)

        except json.JSONDecodeError:
            self.get_logger().error('LLM returned invalid JSON')
            return {"action": "unknown", "params": {}}
        except Exception as e:
            self.get_logger().error(f'LLM query failed: {e}')
            return {"action": "unknown", "params": {}}

    def run_loop(self):
        while rclpy.ok():
            try:
                user_input = input('\nCommand: ').strip()
                if not user_input:
                    continue

                cmd = self.query_llm(user_input)

                if cmd['action'] == 'unknown':
                    print('Could not understand command. Try: "take off to 5 meters"')
                    continue

                # Publish to offboard_control node
                msg = String()
                msg.data = json.dumps(cmd)
                self.command_pub.publish(msg)
                print(f'Sent: {msg.data}')

            except KeyboardInterrupt:
                break


def main(args=None):
    rclpy.init(args=args)
    node = LLMCommander()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()