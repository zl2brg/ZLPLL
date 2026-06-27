#!/usr/bin/env python3
import sys
import subprocess

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 generate_q65_symbols.py '<message>'")
        sys.exit(1)
        
    msg = sys.argv[1]
    
    # Run q65code
    try:
        res = subprocess.run(["q65code", msg], capture_output=True, text=True, check=True)
    except Exception as e:
        print(f"Error running q65code: {e}\nMake sure 'q65code' is installed and in your PATH.")
        sys.exit(1)
        
    lines = res.stdout.split('\n')
    symbols = []
    capture = False
    for line in lines:
        if "Channel symbols (85 total)" in line:
            capture = True
            continue
        if capture:
            if not line.strip():
                if len(symbols) >= 85:
                    break
                continue
            parts = line.split()
            for part in parts:
                try:
                    symbols.append(int(part))
                except ValueError:
                    pass
            if len(symbols) >= 85:
                break
                
    if len(symbols) < 85:
        print("Error: Could not extract 85 symbols from q65code output.")
        sys.exit(1)
        
    # Output C code
    symbols = symbols[:85]
    print(f"// Q65 message symbols for: \"{msg}\"")
    print("const uint8_t q65_symbols[85] PROGMEM = {")
    for i in range(0, 85, 10):
        chunk = symbols[i:i+10]
        chunk_str = ", ".join(f"{s:2d}" for s in chunk)
        if i + 10 < 85:
            print(f"    {chunk_str},")
        else:
            print(f"    {chunk_str}")
    print("};")

if __name__ == '__main__':
    main()
