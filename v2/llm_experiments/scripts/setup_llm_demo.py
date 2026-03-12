#!/usr/bin/env python3
"""
LLM Demo Setup Script for SCOTL Controller Comparison
This script helps you set up and test different LLM configurations for SCOTL
"""

import os
import sys
import subprocess
import time

def check_api_keys():
    """Check which API keys are available"""
    print("Checking API Keys...")
    print("-" * 30)
    
    openai_key = os.environ.get('OPENAI_API_KEY')
    anthropic_key = os.environ.get('ANTHROPIC_API_KEY')
    
    print(f"OpenAI API Key: {'SET' if openai_key else 'NOT SET'}")
    print(f"Anthropic API Key: {'SET' if anthropic_key else 'NOT SET'}")
    
    return bool(openai_key), bool(anthropic_key)

def check_ollama():
    """Check if Ollama is running for local models"""
    print("\nChecking Ollama (for local models)...")
    print("-" * 40)
    
    try:
        result = subprocess.run(['ollama', 'list'], capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            print("Ollama is running!")
            print("Available models:")
            for line in result.stdout.split('\n'):
                if line.strip() and not line.startswith('NAME'):
                    print(f"  - {line.strip()}")
            return True
        else:
            print("Ollama not running or not installed")
            return False
    except (subprocess.TimeoutExpired, FileNotFoundError):
        print("Ollama not found or not running")
        return False

def setup_instructions():
    """Print setup instructions"""
    print("\n" + "="*60)
    print("LLM SETUP INSTRUCTIONS")
    print("="*60)
    
    print("\n1. OPENAI API SETUP (for GPT models):")
    print("   a) Get API key from: https://platform.openai.com/api-keys")
    print("   b) Set environment variable:")
    print("      PowerShell: $env:OPENAI_API_KEY='your-key-here'")
    print("      CMD: set OPENAI_API_KEY=your-key-here")
    
    print("\n2. ANTHROPIC API SETUP (for Claude models):")
    print("   a) Get API key from: https://console.anthropic.com/")
    print("   b) Set environment variable:")
    print("      PowerShell: $env:ANTHROPIC_API_KEY='your-key-here'")
    print("      CMD: set ANTHROPIC_API_KEY=your-key-here")
    
    print("\n3. LOCAL MODEL SETUP (for TinyLlama):")
    print("   a) Download Ollama from: https://ollama.ai/")
    print("   b) Install TinyLlama: ollama pull tinyllama")
    print("   c) Start server: ollama serve")
    
    print("\n4. TEST YOUR SETUP:")
    print("   python test_llm_simple.py")

def run_demo_comparison():
    """Run a demo comparison with available models"""
    print("\n" + "="*60)
    print("RUNNING LLM COMPARISON DEMO")
    print("="*60)
    
    # Check what's available
    openai_available, anthropic_available = check_api_keys()
    ollama_available = check_ollama()
    
    if not any([openai_available, anthropic_available, ollama_available]):
        print("\nNo LLMs available for testing!")
        print("Please set up at least one LLM option above.")
        return
    
    # Import and run the comparison
    try:
        from experiments.llm_comparison_experiment import LLMComparisonExperiment
        
        print("\nStarting LLM comparison experiment...")
        experiment = LLMComparisonExperiment(hours=2, dt=1.0, seed=42)
        
        # Run the experiment
        results = experiment.run_comprehensive_experiment()
        
        print("\nResults Summary:")
        print("-" * 30)
        for controller_name, metrics in results.items():
            if 'IAE' in metrics:
                print(f"{controller_name}: IAE={metrics['IAE']:.2f}, Energy={metrics['Energy']:.2f}")
        
        print(f"\nResults saved to: llm_comparison_results/")
        
    except ImportError as e:
        print(f"Could not import experiment module: {e}")
        print("Make sure you're in the correct directory with all required files.")
    except Exception as e:
        print(f"Error running experiment: {e}")

def main():
    """Main function"""
    print("SCOTL LLM Setup and Demo")
    print("=" * 60)
    
    # Check current setup
    openai_available, anthropic_available = check_api_keys()
    ollama_available = check_ollama()
    
    # Show setup instructions if needed
    if not any([openai_available, anthropic_available, ollama_available]):
        setup_instructions()
        
        print("\n" + "="*60)
        print("QUICK SETUP OPTIONS")
        print("="*60)
        print("\nOption 1: Set up OpenAI API (Recommended)")
        print("  - Most reliable and well-tested")
        print("  - Supports GPT-3.5, GPT-4, GPT-4o, GPT-4-turbo")
        print("  - Cost: ~$0.01-0.05 per hour of simulation")
        
        print("\nOption 2: Set up Anthropic API")
        print("  - Good alternative with Claude models")
        print("  - Supports Claude-3 Haiku, Sonnet, Opus")
        print("  - Cost: ~$0.005-0.02 per hour of simulation")
        
        print("\nOption 3: Set up Local Ollama")
        print("  - Free after setup")
        print("  - Supports TinyLlama and other local models")
        print("  - No API costs, but requires local compute")
        
        print("\nAfter setting up any option, run:")
        print("  python setup_llm_demo.py --run-demo")
        
    else:
        # Run demo if LLMs are available
        print(f"\nFound available LLMs:")
        if openai_available:
            print("  - OpenAI models (GPT-3.5, GPT-4, etc.)")
        if anthropic_available:
            print("  - Anthropic models (Claude-3)")
        if ollama_available:
            print("  - Local models (TinyLlama)")
        
        response = input("\nRun LLM comparison demo? (y/n): ").lower().strip()
        if response in ['y', 'yes']:
            run_demo_comparison()

if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--run-demo":
        run_demo_comparison()
    else:
        main()
