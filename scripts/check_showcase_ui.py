#!/usr/bin/env python3
"""Check the live three-robot showcase in Firefox without executing a draft."""
import argparse
import json
from pathlib import Path
import tempfile

from selenium import webdriver
from selenium.common.exceptions import StaleElementReferenceException
from selenium.webdriver.firefox.options import Options
from selenium.webdriver.firefox.service import Service
from selenium.webdriver.support.ui import WebDriverWait


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Active Mock showcase run with dashboard.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--driver', type=Path, required=True)
    parser.add_argument('--firefox')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    url = json.loads((args.run/'dashboard.json').read_text())['url']

    with tempfile.TemporaryDirectory(prefix='sar-firefox-', dir=Path.home()) as profile:
        options = Options()
        for option in ('-headless', '-profile', profile):
            options.add_argument(option)
        if args.firefox:
            options.binary_location = args.firefox
        browser = webdriver.Firefox(service=Service(args.driver, log_output=str(args.output/'geckodriver.log')),
                                    options=options)
        try:
            browser.set_window_size(1440, 1080)
            browser.get(url)
            wait = WebDriverWait(browser, 110, ignored_exceptions=(StaleElementReferenceException,))
            element = lambda css: browser.find_element('css selector', css)
            latest = lambda js: browser.execute_script('return window.navigationDebug?.latest?.'+js)
            wait.until(lambda _: len(browser.find_elements('css selector', '#fleet-cards button'))==3 and
                       element('#ai-panel').is_displayed() and latest('time')>3)
            assert '研究站' in element('#mission-title').text
            assert element('#ai-backend').text == '离线 Mock'

            element('[data-robot="sduog-b"]').click()
            wait.until(lambda _: latest('team.id')=='sduog-b' and latest('camera'))
            assert element('[data-robot="sduog-b"]').get_attribute('aria-pressed')=='true'
            assert '融合栅格' in element('#map-source').text
            browser.get_full_page_screenshot_as_file(str((args.output/'console.png').resolve()))
            skill = element('#skill-detail').text

            element('#freeze').click()
            observed = element('#time').text
            initial = latest('frame')
            wait.until(lambda _: latest('frame')>initial)
            assert element('#time').text==observed
            element('#freeze').click()

            element('[data-prompt="汇报各机器人当前状态"]').click()
            wait.until(lambda _: 'rosbot-c' in element('#ai-chat .ai-status').text)
            element('#ai-message').send_keys('让 sduog-a 恢复自主搜救')
            element('#ai-send').click()
            wait.until(lambda _: browser.find_elements('css selector', '#ai-tasks [data-state="proposed"]'))
            proposal = '#ai-tasks [data-state="proposed"]'
            wait.until(lambda _: '待人工确认' in element(proposal).text)
            browser.get_full_page_screenshot_as_file(str((args.output/'proposal.png').resolve()))
            def discard_draft(_):
                # The status poll can replace the card while Firefox takes a screenshot.
                if not browser.find_elements('css selector', '#ai-tasks [data-state="cancelled"]'):
                    element(f'{proposal} button:last-child').click()
                return True
            wait.until(discard_draft)
            wait.until(lambda _: browser.find_elements('css selector', '#ai-tasks [data-state="cancelled"]'))

            browser.set_window_size(730, 1050)
            wait.until(lambda _: browser.execute_script('return innerWidth<=750'))
            assert browser.execute_script('return document.body.scrollWidth<=innerWidth+2')
            browser.get_full_page_screenshot_as_file(str((args.output/'narrow.png').resolve()))
            result = {'passed': True, 'browser': browser.capabilities['browserVersion'], 'robot_cards': 3,
                      'observed_skill': skill, 'frozen_while_frames_advance': True,
                      'mock_status': True, 'draft_discarded': True, 'task_executed': False, 'narrow_layout': True}
            (args.output/'check.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
            print('PASS: live showcase dashboard, Mock draft, robot selection, freeze and narrow layout', flush=True)
        finally:
            browser.quit()


if __name__ == '__main__':
    main()
