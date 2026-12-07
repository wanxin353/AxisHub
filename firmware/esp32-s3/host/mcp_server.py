import asyncio
import os
import sys

import mcp.types as types
from mcp.server import Server
from mcp.server.stdio import stdio_server

from axis_link import Board


async def main():
    board = Board()
    await board.connect(os.environ.get("AXISHUB_PORT", ""))
    server = Server("AxisHub")
    lock = asyncio.Lock()

    @server.list_tools()
    async def list_tools():
        return [types.Tool.model_validate(tool) for tool in board.tools]

    @server.call_tool()
    async def call_tool(name, arguments):
        async with lock:
            result = await board.tool(name, arguments)
        if result.get("isError"):
            raise ValueError(result["content"][0]["text"])
        return [types.TextContent.model_validate(item) for item in result["content"]]

    try:
        async with stdio_server() as (reader, writer):
            await server.run(reader, writer, server.create_initialization_options())
    finally:
        await board.disconnect()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except Exception as error:
        sys.exit(f"AxisHub MCP: {error}")

