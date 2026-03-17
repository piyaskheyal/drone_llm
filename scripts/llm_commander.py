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

{"action": "takeoff",     "params": {"altitude": <float, meters>}}
{"action": "land",        "params": {}}
{"action": "return_home", "params": {}}
{"action": "move_to",     "params": {"forward": <float>, "right": <float>, "up": <float>}}
{"action": "circle",      "params": {"radius": <float>, "altitude": <float or null>, "speed": <float, default 0.3>}}
{"action": "square",      "params": {"side": <float>, "altitude": <float or null>}}

Rules:
- Altitude: if the user does not mention altitude, always use null (means retain current).
- move_to uses body-frame offsets in meters:
    forward = ahead of drone, negative = backward
    right   = right of drone, negative = left
    up      = altitude change, negative = down
- "go up 3 meters" → forward=0, right=0, up=3
- "go up 3 more meters" → forward=0, right=0, up=3
- "move forward 10 meters" → forward=10, right=0, up=0
- "move left 5 meters" → forward=0, right=-5, up=0
- land has no params — never add altitude to it.
- return_home triggers RTL — drone returns and lands at takeoff point.

Examples:
User: "take off to 7 meters"
{"action": "takeoff", "params": {"altitude": 7.0}}

User: "go up 3 more meters"
{"action": "move_to", "params": {"forward": 0.0, "right": 0.0, "up": 3.0}}

User: "move forward 20 meters"
{"action": "move_to", "params": {"forward": 20.0, "right": 0.0, "up": 0.0}}

User: "move left 5 meters"
{"action": "move_to", "params": {"forward": 0.0, "right": -5.0, "up": 0.0}}

User: "fly in a circle with 10 meter radius"
{"action": "circle", "params": {"radius": 10.0, "altitude": null, "speed": 0.3}}

User: "fly in a square with 8 meter sides"
{"action": "square", "params": {"side": 8.0, "altitude": null}}

User: "fly in a square with 8 meter sides at 6 meters"
{"action": "square", "params": {"side": 8.0, "altitude": 6.0}}

User: "come back home"
{"action": "return_home", "params": {}}

User: "land"
{"action": "land", "params": {}}

If the command is not a supported action, respond with:
{"action": "unknown", "params": {}}
"""

class LLMCommander(Node):
    def __init__(self):
        super().__init__('llm_commander')

        self.command_pub = self.create_publisher(String, '/drone/command', 10)

        self.client = OpenAI(
            base_url="http://localhost:1234/v1",
            api_key="not-needed"
        )

        self.get_logger().info('LLM Commander ready. Type a flight command:')
        self.run_loop()

    def query_llm(self, user_input: str) -> dict:
        try:
            response = self.client.chat.completions.create(
                model="local-model",
                messages=[
                    {"role": "system", "content": SYSTEM_PROMPT},
                    {"role": "user",   "content": user_input}
                ],
                temperature=0.0,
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

if __name__ == '__main__':
    main()