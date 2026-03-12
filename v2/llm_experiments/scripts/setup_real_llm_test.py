#!/usr/bin/env python3
"""
Real LLM Test Setup Script
Helps you set up and test SCOTL with real LLM APIs
"""

import os
import sys
import subprocess

def check_and_setup_api_keys():
    """Check current API keys and provide setup instructions"""
    print("Real LLM API Setup for SCOTL")
    print("=" * 40)
    
    openai_key = os.environ.get('OPENAI_API_KEY')
    anthropic_key = os.environ.get('ANTHROPIC_API_KEY')
    
    print(f"Current API Keys:")
    print(f"  OpenAI: {'SET' if openai_key else 'NOT SET'}")
    print(f"  Anthropic: {'SET' if anthropic_key else 'NOT SET'}")
    
    if not openai_key and not anthropic_key:
        print("\nNo API keys found. Here's how to set them up:")
        print("\n1. CLAUDE-3 SETUP (Recommended - Best Performance):")
        print("   a) Go to: https://console.anthropic.com/")
        print("   b) Sign up/login and get API key")
        print("   c) Set environment variable:")
        print("      PowerShell: $env:ANTHROPIC_API_KEY='your-key-here'")
        print("      CMD: set ANTHROPIC_API_KEY=your-key-here")
        
        print("\n2. OPENAI SETUP (Alternative):")
        print("   a) Go to: https://platform.openai.com/api-keys")
        print("   b) Sign up/login and get API key")
        print("   c) Set environment variable:")
        print("      PowerShell: $env:OPENAI_API_KEY='your-key-here'")
        print("      CMD: set OPENAI_API_KEY=your-key-here")
        
        print("\n3. TEST YOUR SETUP:")
        print("   python test_llm_simple.py")
        
        return False
    
    return True

def run_real_llm_test():
    """Run test with real LLMs"""
    print("\nRunning Real LLM Test...")
    print("-" * 30)
    
    try:
        # Import the comparison module
        from controllers.scotl_llm_comparison import test_llm_availability, make_scotl_with_llm
        import numpy as np
        
        # Test availability
        availability = test_llm_availability()
        available_llms = [name for name, available in availability.items() if available]
        
        if not available_llms:
            print("No LLMs available! Please set up API keys first.")
            return False
        
        print(f"Available LLMs: {', '.join(available_llms)}")
        
        # Test each available LLM
        for llm_name in available_llms:
            print(f"\nTesting {llm_name}...")
            try:
                controller = make_scotl_with_llm(llm_name)
                
                # Test parameter generation
                controller._update_scotl_params(3600.0, 0.5, 0.48)
                params = controller.last_params
                
                print(f"  Generated parameters: {params}")
                print(f"  ✓ {llm_name} working correctly")
                
            except Exception as e:
                print(f"  ✗ {llm_name} failed: {e}")
        
        return True
        
    except ImportError as e:
        print(f"Import error: {e}")
        print("Make sure you're in the correct directory with all required files.")
        return False
    except Exception as e:
        print(f"Error: {e}")
        return False

def run_quick_comparison():
    """Run a quick comparison with available LLMs"""
    print("\nRunning Quick LLM Comparison...")
    print("-" * 35)
    
    try:
        from experiments.llm_comparison_experiment import LLMComparisonExperiment
        
        # Run 2-hour comparison
        experiment = LLMComparisonExperiment(hours=2, dt=1.0, seed=42)
        results = experiment.run_comprehensive_experiment()
        
        print("\nQuick Comparison Results:")
        print("-" * 25)
        for controller_name, metrics in results.items():
            if 'IAE' in metrics and metrics['IAE'] != float('inf'):
                print(f"{controller_name}: IAE={metrics['IAE']:.2f}, Energy={metrics['Energy']:.2f}")
        
        print(f"\nResults saved to: llm_comparison_results/")
        return True
        
    except Exception as e:
        print(f"Error running comparison: {e}")
        return False

def main():
    """Main function"""
    print("SCOTL Real LLM Test Setup")
    print("=" * 50)
    
    # Check API keys
    if not check_and_setup_api_keys():
        print("\nPlease set up API keys and run this script again.")
        return
    
    # Test real LLMs
    if not run_real_llm_test():
        print("\nReal LLM test failed. Please check your setup.")
        return
    
    # Ask if user wants to run comparison
    print("\n" + "=" * 50)
    response = input("Run quick LLM comparison? (y/n): ").lower().strip()
    if response in ['y', 'yes']:
        run_quick_comparison()
    
    print("\n" + "=" * 50)
    print("NEXT STEPS:")
    print("=" * 50)
    print("1. For full comparison: python experiments/llm_comparison_experiment.py")
    print("2. For 24-hour test: python experiments/run_compare_all.py --hours 24")
    print("3. For custom test: python setup_llm_demo.py --run-demo")
    print("\nBased on the demo results, Claude-3 should give the best performance!")

if __name__ == "__main__":
    main()
