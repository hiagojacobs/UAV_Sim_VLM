def render_qr_scanner(user_text=""):
    """
    Prompt for reading QR codes.
    Returns: { "qr_found": true/false, "qr_text": "string" }
    """
    p = (
        "You are an AI assistant in an autonomous drone. Analyze the downward "
        "or forward camera image and read any QR codes or high-contrast navigation markers.\n\n"
        "If you see a QR code or text marker, extract its text.\n"
        "Return the result as a strict JSON object with these keys:\n"
        '  "qr_found": boolean,\n'
        '  "qr_text": "extracted text here"\n\n'
    )
    if user_text:
        p += f"User Priority Instruction: {user_text}\n\n"
    p += "Respond ONLY with valid JSON."
    return p

def render_target_centering(target_type, user_text=""):
    """
    Prompt for centering on targets: 'H-pad', 'T1-marker', 'Tower', 'Building'
    Returns: { "target_detected": true/false, "center_x": float, "center_y": float }
    """
    p = (
        f"You are an AI assistant in an autonomous drone. Look for the '{target_type}'.\n\n"
        f"Target characteristics:\n"
        "- H-pad: Large white 'H' on a blue circle.\n"
        "- T1-marker: Red cross on the ground.\n"
        "- Tower: A tall utility inspection tower.\n"
        "- Building: A rectangular structure with QR codes.\n\n"
        "If you see the target, provide its center coordinates normalized to [-1.0, 1.0].\n"
        "Where (0,0) is the center, (-1, -1) is top-left.\n"
        "Return the result as a strict JSON object with these keys:\n"
        '  "target_detected": boolean,\n'
        '  "center_x": float (-1.0 to 1.0),\n'
        '  "center_y": float (-1.0 to 1.0)\n\n'
    )
    if user_text:
        p += f"User Priority Instruction: {user_text}\n\n"
    p += "Respond ONLY with valid JSON."
    return p

def render_indoor_navigation(user_text=""):
    """
    Prompt for navigating the indoor path (black dashed line on white floor).
    Returns: { "line_detected": true/false, "lateral_offset": float, "yaw_correction": float }
    """
    p = (
        "You are an AI assistant for a drone flying indoors. Follow the black dashed line on the white floor.\n\n"
        "Return a JSON object with:\n"
        '  "line_detected": boolean,\n'
        '  "lateral_offset": float (-1.0 to 1.0, positive means line is to the right),\n'
        '  "yaw_correction": float (-1.0 to 1.0, positive means turn right)\n\n'
    )
    if user_text:
        p += f"User Priority Instruction: {user_text}\n\n"
    p += "Respond ONLY with valid JSON."
    return p

def render_visual_copilot(user_text=""):
    """
    Prompt for the visual copilot assisting the FSM.
    Returns: Ultra-flat JSON schema for maximum reliability.
    """
    p = (
        "You are an AI visual copilot for a drone. Analyze the image and return a JSON object with these EXACT keys:\n"
        "{\n"
        '  "line_visible": boolean,\n'
        '  "line_pos": "left|center|right|none",\n'
        '  "qr_visible": boolean,\n'
        '  "qr_data": "text_here_or_none",\n'
        '  "qr_pos": "ahead|behind|left|right|center|none",\n'
        '  "cone_visible": boolean,\n'
        '  "advice": "move_left|move_right|go_forward|hold",\n'
        '  "reason": "short explanation"\n'
        "}\n"
        "IMPORTANT: The image may contain degraded/broken QR codes where the square graphic is damaged/noisy, but clear TEXT is printed on the ground below it (e.g., 'N,E,S,W,0', 'W,W,W,W,2', 'INSUL_A'). If you see this text, you MUST set qr_visible to true and extract that exact text into qr_data.\n"
        "Respond ONLY with valid JSON."
    )
    if user_text:
        p += f"\nPriority: {user_text}\n"
    return p
